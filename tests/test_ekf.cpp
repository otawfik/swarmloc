#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "swarmloc/ekf.hpp"
#include "swarmloc/rng.hpp"

using namespace swarmloc;
using Catch::Approx;

namespace {

bool symmetric_psd(const Mat9& P) {
  if ((P - P.transpose()).cwiseAbs().maxCoeff() > 1e-12 * (1.0 + P.cwiseAbs().maxCoeff())) {
    return false;
  }
  const auto eig = Eigen::SelfAdjointEigenSolver<Mat9>(P).eigenvalues();
  return eig.minCoeff() >= -1e-12;
}

}  // namespace

TEST_CASE("GPS update matches a hand-computed Kalman step") {
  // Position variance 4, velocity variance 1, cov(p_x, v_x) = 1.
  // R = 1 on every axis. Innovation (2, 0, 0).
  //   S_xx = 4 + 1 = 5
  //   K_px = 4/5 = 0.8,  K_vx = 1/5 = 0.2
  //   p_x += 0.8 * 2 = 1.6, v_x += 0.2 * 2 = 0.4
  //   P_pp' = 4 - 4*4/5 = 0.8, P_pv' = 1 - 4*1/5 = 0.2, P_vv' = 1 - 1/5 = 0.8
  Ekf f;
  f.P = Mat9::Identity();
  f.P.block<3, 3>(0, 0) = 4.0 * Mat3::Identity();
  f.P(0, 3) = f.P(3, 0) = 1.0;
  const UpdateInfo info = f.update_position(Vec3(2.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0), 0.0);
  REQUIRE(info.accepted);
  CHECK(info.nis == Approx(4.0 / 5.0));
  CHECK(f.x(0) == Approx(1.6));
  CHECK(f.x(3) == Approx(0.4));
  CHECK(f.x(1) == Approx(0.0).margin(1e-15));
  CHECK(f.P(0, 0) == Approx(0.8));
  CHECK(f.P(0, 3) == Approx(0.2));
  CHECK(f.P(3, 3) == Approx(0.8));
  CHECK(f.P(1, 1) == Approx(0.8));
}

TEST_CASE("predict propagates a constant acceleration exactly and grows P") {
  Ekf f;
  f.x.segment<3>(3) = Vec3(1.0, 0.0, 0.0);
  f.x.segment<3>(6) = Vec3(0.0, 0.0, 0.5);  // bias estimate
  f.P = 1e-6 * Mat9::Identity();
  ImuNoise noise;
  for (int k = 0; k < 100; ++k) f.predict(Vec3(0.0, 2.0, 0.5), 0.01, noise);
  // After 1 s: x = 1 (velocity), y = 0.5 * 2 * 1 = 1, z = 0 (bias cancels)
  CHECK(f.x(0) == Approx(1.0));
  CHECK(f.x(1) == Approx(1.0));
  CHECK(f.x(2) == Approx(0.0).margin(1e-12));
  CHECK(f.P(0, 0) > 1e-6);
  // Unknown bias couples into velocity: cov(v, b) = -t * var(b) < 0.
  CHECK(f.P(3, 6) < 0.0);
}

TEST_CASE("block-written predict equals the dense F P F^T + Q") {
  Rng rng(4);
  Eigen::Matrix<double, 9, 9> A;
  for (int i = 0; i < 9; ++i)
    for (int j = 0; j < 9; ++j) A(i, j) = rng.normal();
  Ekf f;
  f.P = A * A.transpose();
  const Mat9 P0 = f.P;
  const double dt = 0.01;
  ImuNoise noise;
  f.predict(Vec3::Zero(), dt, noise);
  Mat9 F = Mat9::Identity();
  F.block<3, 3>(0, 3) = dt * Mat3::Identity();
  F.block<3, 3>(0, 6) = -0.5 * dt * dt * Mat3::Identity();
  F.block<3, 3>(3, 6) = -dt * Mat3::Identity();
  Ekf g;
  g.P = Mat9::Zero();
  g.predict(Vec3::Zero(), dt, noise);  // g.P is now Q alone
  const Mat9 dense = F * P0 * F.transpose() + g.P;
  CHECK((f.P - dense).cwiseAbs().maxCoeff() < 1e-12);
}

TEST_CASE("covariance stays symmetric PSD through long mixed sequences") {
  Rng rng(7);
  for (RangeFusion fusion : {RangeFusion::Naive, RangeFusion::CI}) {
    Ekf f;
    ImuNoise noise;
    for (int k = 0; k < 6000; ++k) {
      f.predict(Vec3(rng.normal(), rng.normal(), rng.normal()), 0.01, noise);
      if (k % 20 == 0) {
        f.update_position(f.pos() + Vec3(rng.normal(), rng.normal(), rng.normal()),
                          Vec3(1.0, 1.0, 1.5), 16.0);
      }
      if (k % 10 == 0) {
        const Vec3 anchor = f.pos() + Vec3(rng.uniform(-20, 20), rng.uniform(-20, 20), 1.0);
        const Mat3 anchor_cov = rng.uniform(0.01, 4.0) * Mat3::Identity();
        f.update_range(anchor, anchor_cov, (f.pos() - anchor).norm() + 0.1 * rng.normal(), 0.01,
                       fusion, 10.8);
      }
      REQUIRE(symmetric_psd(f.P));
    }
  }
}

TEST_CASE("chi-square gate rejects a planted GPS outlier and keeps the state") {
  Ekf f;
  f.P = Mat9::Identity();
  const Vec9 before = f.x;
  const Mat9 P_before = f.P;
  // 30 m jump with S = 2 I: NIS = 900 / 2 = 450, far above chi2(3, 0.999) = 16.27.
  const UpdateInfo bad = f.update_position(Vec3(30.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0), 16.27);
  CHECK_FALSE(bad.accepted);
  CHECK(bad.nis == Approx(450.0));
  CHECK(f.x == before);
  CHECK(f.P == P_before);
  // A fix inside the gate is accepted.
  const UpdateInfo good = f.update_position(Vec3(1.0, -1.0, 0.5), Vec3(1.0, 1.0, 1.0), 16.27);
  CHECK(good.accepted);
}

TEST_CASE("range update moves the estimate along the line of sight only") {
  Ekf f;
  f.x.segment<3>(0) = Vec3(10.0, 0.0, 0.0);
  f.P = Mat9::Identity();
  // Neighbour at the origin, perfectly known; measured range 9 (estimate says 10).
  const UpdateInfo info =
      f.update_range(Vec3::Zero(), Mat3::Zero(), 9.0, 0.01, RangeFusion::CI, 0.0);
  REQUIRE(info.accepted);
  CHECK(info.omega == 1.0);  // no unknown correlation with a perfect anchor
  // Scalar update: K = 1 / (1 + 0.01), dx = K * (9 - 10)
  CHECK(f.x(0) == Approx(10.0 - 1.0 / 1.01));
  CHECK(f.x(1) == Approx(0.0).margin(1e-12));
  CHECK(f.P(0, 0) == Approx(1.0 - 1.0 / 1.01));
  CHECK(f.P(1, 1) == Approx(1.0));
}

TEST_CASE("range update is skipped when linearisation error would dominate") {
  Ekf f;
  f.x.segment<3>(0) = Vec3(1.0, 0.0, 0.0);
  f.P = 25.0 * Mat9::Identity();  // 5 m sigma at 1 m distance
  const Vec9 before = f.x;
  const UpdateInfo info =
      f.update_range(Vec3::Zero(), Mat3::Identity(), 1.0, 0.01, RangeFusion::Naive, 0.0);
  CHECK_FALSE(info.used);
  CHECK(f.x == before);
}

TEST_CASE("range Jacobian matches central finite differences") {
  Rng rng(21);
  for (int trial = 0; trial < 200; ++trial) {
    Vec9 x;
    for (int k = 0; k < 9; ++k) x(k) = rng.uniform(-30.0, 30.0);
    const Vec3 anchor(rng.uniform(-30.0, 30.0), rng.uniform(-30.0, 30.0), rng.uniform(15.0, 25.0));
    const RangeModel m = range_model(x, anchor);
    if (m.dist < 0.5) continue;  // the model is not smooth at the anchor itself
    CHECK(m.dist == Approx((x.segment<3>(0) - anchor).norm()));
    const double h = 1e-5;
    for (int k = 0; k < 9; ++k) {
      Vec9 xp = x, xm = x;
      xp(k) += h;
      xm(k) -= h;
      const double fd = (range_model(xp, anchor).dist - range_model(xm, anchor).dist) / (2.0 * h);
      CHECK(m.H(0, k) == Approx(fd).margin(1e-8));
    }
    // Velocity and bias do not enter a range.
    CHECK(m.H.block<1, 6>(0, 3).cwiseAbs().maxCoeff() == 0.0);
  }
}

TEST_CASE("transition matrix matches finite differences of the propagation") {
  const double dt = 0.01;
  const Mat9 F = transition_matrix(dt);
  const ImuNoise noise;
  Rng rng(22);
  Vec9 x0;
  for (int k = 0; k < 9; ++k) x0(k) = rng.uniform(-5.0, 5.0);
  const Vec3 accel(0.7, -1.3, 0.4);
  auto propagate = [&](const Vec9& x) {
    Ekf f;
    f.x = x;
    f.predict(accel, dt, noise);
    return f.x;
  };
  const double h = 1e-4;
  for (int k = 0; k < 9; ++k) {
    Vec9 xp = x0, xm = x0;
    xp(k) += h;
    xm(k) -= h;
    const Vec9 column = (propagate(xp) - propagate(xm)) / (2.0 * h);
    CHECK((column - F.col(k)).cwiseAbs().maxCoeff() < 1e-9);
  }
  // With the noise switched off the covariance moves as F P F^T exactly.
  Ekf f;
  Mat9 A;
  for (int r = 0; r < 9; ++r)
    for (int c = 0; c < 9; ++c) A(r, c) = rng.uniform(-1.0, 1.0);
  f.P = A * A.transpose() + Mat9::Identity();
  const Mat9 expected = F * f.P * F.transpose();
  f.predict(accel, dt, ImuNoise{0.0, 0.0});
  CHECK((f.P - expected).cwiseAbs().maxCoeff() < 1e-12);
}

TEST_CASE("filter is consistent on data drawn from its own model (Monte Carlo NEES)") {
  // Truth follows exactly the model the filter assumes: white accelerometer
  // noise, bias random walk, GPS with the stated sigmas, no outliers. Then the
  // NEES averaged over runs must sit inside its chi-square band. This is the
  // check that Q, R and the update are mutually correct, separate from the
  // full simulator.
  const double dt = 0.01;
  const ImuNoise noise;
  const Vec3 gps_sigma(1.0, 1.0, 1.5);
  const int runs = 400, steps = 1500;
  double nees_sum = 0.0, nis_sum = 0.0;
  long nis_count = 0;
  for (int run = 0; run < runs; ++run) {
    Rng rng(1000 + run);
    auto normal3 = [&]() {
      const double a = rng.normal(), b = rng.normal(), c = rng.normal();
      return Vec3(a, b, c);
    };
    Vec3 p = Vec3::Zero(), v = Vec3::Zero();
    Vec3 bias = 0.1 * normal3();
    Ekf f;
    f.P.setZero();
    f.P.block<3, 3>(0, 0) = 1.0 * Mat3::Identity();
    f.P.block<3, 3>(3, 3) = 0.04 * Mat3::Identity();
    f.P.block<3, 3>(6, 6) = 0.01 * Mat3::Identity();
    f.x.setZero();
    f.x.segment<3>(0) = p + 1.0 * normal3();
    f.x.segment<3>(3) = v + 0.2 * normal3();
    for (int k = 0; k < steps; ++k) {
      if (k % 20 == 0) {
        const Vec3 z = p + gps_sigma.cwiseProduct(normal3());
        const UpdateInfo info = f.update_position(z, gps_sigma, 0.0);
        nis_sum += info.nis;
        ++nis_count;
      }
      const Vec3 a_true(std::sin(0.01 * k), 0.5 * std::cos(0.02 * k), 0.1);
      const Vec3 imu = a_true + bias + noise.accel_density / std::sqrt(dt) * normal3();
      p += v * dt + 0.5 * a_true * dt * dt;
      v += a_true * dt;
      f.predict(imu, dt, noise);
      bias += noise.bias_walk_density * std::sqrt(dt) * normal3();
    }
    Vec9 err;
    err << f.pos() - p, f.vel() - v, f.bias() - bias;
    nees_sum += err.dot(f.P.ldlt().solve(err));
  }
  // chi2(9 * 400) / 400: 99.9% two-sided band is about [8.31, 9.71].
  const double nees_mean = nees_sum / runs;
  CHECK(nees_mean > 8.31);
  CHECK(nees_mean < 9.71);
  // chi2(3 * 30000) / 30000: mean 3, sigma 0.014.
  const double nis_mean = nis_sum / static_cast<double>(nis_count);
  CHECK(nis_mean == Approx(3.0).margin(0.06));
}
