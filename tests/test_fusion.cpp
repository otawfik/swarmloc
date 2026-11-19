#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "swarmloc/ekf.hpp"
#include "swarmloc/fusion.hpp"
#include "swarmloc/rng.hpp"

using namespace swarmloc;
using Catch::Approx;

namespace {

Mat3 random_spd(Rng& rng, double scale) {
  Mat3 A;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) A(i, j) = rng.normal();
  return scale * (A * A.transpose() + 0.1 * Mat3::Identity());
}

double min_eig(const Mat3& M) {
  return Eigen::SelfAdjointEigenSolver<Mat3>(0.5 * (M + M.transpose())).eigenvalues().minCoeff();
}

// A random joint covariance [[Pa, Pab], [Pab^T, Pb]] with correlation rho.
Eigen::Matrix<double, 6, 6> random_joint(Rng& rng, double rho) {
  const Mat3 La = random_spd(rng, 1.0).llt().matrixL();
  const Mat3 Lb = random_spd(rng, 1.0).llt().matrixL();
  // ea = La z1, eb = Lb (rho z1 + sqrt(1 - rho^2) z2), z1 and z2 independent N(0, I).
  Eigen::Matrix<double, 6, 6> L = Eigen::Matrix<double, 6, 6>::Zero();
  L.block<3, 3>(0, 0) = La;
  L.block<3, 3>(3, 0) = rho * Lb;
  L.block<3, 3>(3, 3) = std::sqrt(1.0 - rho * rho) * Lb;
  return L * L.transpose();
}

}  // namespace

TEST_CASE("fusing an estimate with itself: naive halves P, CI does not") {
  Rng rng(3);
  const Mat3 P = random_spd(rng, 2.0);
  const Vec3 x(1.0, 2.0, 3.0);
  const Fused naive = naive_fuse(x, P, x, P);
  const Fused ci = ci_fuse(x, P, x, P);
  CHECK((naive.P - 0.5 * P).norm() < 1e-9);  // double counting: twice the information
  CHECK((ci.P - P).norm() < 1e-9);           // CI: nothing new learned
}

TEST_CASE("CI is never smaller than the true error covariance, for any correlation") {
  // For each random case, compute the actual covariance of the fused error
  // given the true cross-covariance, and check that P_reported - P_true is PSD.
  Rng rng(11);
  int naive_overconfident = 0;
  for (int trial = 0; trial < 400; ++trial) {
    const double rho = rng.uniform(-0.95, 0.95);
    const auto J = random_joint(rng, rho);
    const Mat3 Pa = J.block<3, 3>(0, 0);
    const Mat3 Pb = J.block<3, 3>(3, 3);
    const Fused ci = ci_fuse(Vec3::Zero(), Pa, Vec3::Zero(), Pb);
    const double w = ci.omega;
    // x = Ka xa + Kb xb, so the error covariance is [Ka Kb] J [Ka Kb]^T.
    Eigen::Matrix<double, 3, 6> K;
    K.block<3, 3>(0, 0) = ci.P * w * Pa.inverse();
    K.block<3, 3>(0, 3) = ci.P * (1.0 - w) * Pb.inverse();
    const Mat3 true_ci = K * J * K.transpose();
    REQUIRE(min_eig(ci.P - true_ci) >= -1e-9);

    const Fused nv = naive_fuse(Vec3::Zero(), Pa, Vec3::Zero(), Pb);
    K.block<3, 3>(0, 0) = nv.P * Pa.inverse();
    K.block<3, 3>(0, 3) = nv.P * Pb.inverse();
    const Mat3 true_naive = K * J * K.transpose();
    if (min_eig(nv.P - true_naive) < -1e-6) ++naive_overconfident;
  }
  // With positively correlated errors naive fusion claims more than it knows.
  CHECK(naive_overconfident > 100);
}

TEST_CASE("CI weight minimises the determinant") {
  Rng rng(5);
  for (int trial = 0; trial < 50; ++trial) {
    const Mat3 Pa = random_spd(rng, 1.0);
    const Mat3 Pb = random_spd(rng, 1.0);
    const Fused ci = ci_fuse(Vec3::Zero(), Pa, Vec3::Zero(), Pb);
    for (double w = 0.0; w <= 1.0; w += 0.01) {
      const double det = (w * Pa.inverse() + (1.0 - w) * Pb.inverse()).inverse().determinant();
      REQUIRE(ci.P.determinant() <= det * (1.0 + 1e-6));
    }
  }
}

TEST_CASE("scalar CI weight for a range is the brute-force minimiser") {
  for (double a : {0.01, 0.5, 4.0}) {
    for (double c : {0.01, 0.5, 4.0}) {
      const double w = ci_scalar_omega(a, c, 0.01, 9);
      double best = 0.0;  // objective at w = 1 (no update) is 0
      for (double v = 0.02; v < 1.0; v += 0.0005) {
        best = std::min(best, ci_scalar_objective(v, a, c, 0.01, 9));
      }
      const double got = w >= 1.0 ? 0.0 : ci_scalar_objective(w, a, c, 0.01, 9);
      CHECK(got <= best + 1e-6);
    }
  }
}

TEST_CASE("CI range update is consistent under unknown correlation, naive is not") {
  // Along the line of sight: own error variance a, neighbour c, correlation
  // rho, range z = x_i - x_j + v with var(v) = r. The posterior variance
  // actually achieved by gain K is
  //   (1-K)^2 a + K^2 (c + r) + 2 K (1-K) cov(e_i, e_j),
  // and must not exceed what the filter reports.
  const double r = 0.01;
  for (double rho : {-0.9, -0.5, 0.0, 0.5, 0.9}) {
    for (double a : {0.1, 1.0, 4.0}) {
      for (double c : {0.1, 1.0, 4.0}) {
        const double cov = rho * std::sqrt(a * c);
        auto achieved = [&](double K) {
          return (1 - K) * (1 - K) * a + K * K * (c + r) + 2 * K * (1 - K) * cov;
        };
        const double w = ci_scalar_omega(a, c, r, 1);
        if (w < 1.0) {
          const double ab = a / w;
          const double reff = c / (1.0 - w) + r;
          const double K = ab / (ab + reff);
          const double reported = (1 - K) * (1 - K) * ab + K * K * reff;
          CHECK(reported >= achieved(K) - 1e-12);
        }
      }
    }
  }
  // Naive with strongly positive correlation reports too little.
  const double a = 1.0, c = 1.0, cov = 0.9;
  const double K = a / (a + c + r);
  const double reported = (1 - K) * a;
  const double actual = (1 - K) * (1 - K) * a + K * K * (c + r) + 2 * K * (1 - K) * cov;
  CHECK(reported < actual);
}

TEST_CASE("repeated naive range fusion with the same neighbour collapses P; CI does not") {
  Ekf naive, ci;
  for (Ekf* f : {&naive, &ci}) {
    f->x.segment<3>(0) = Vec3(10.0, 0.0, 0.0);
    f->P = Mat9::Identity();
  }
  // The same neighbour estimate broadcast 200 times. If its error is the same
  // every time there is one piece of information about it, but naive fusion
  // treats each copy as fresh.
  const Mat3 anchor_cov = Mat3::Identity();
  for (int k = 0; k < 200; ++k) {
    naive.update_range(Vec3::Zero(), anchor_cov, 10.0, 0.01, RangeFusion::Naive, 0.0);
    ci.update_range(Vec3::Zero(), anchor_cov, 10.0, 0.01, RangeFusion::CI, 0.0);
  }
  // With a fixed neighbour error of variance 1, along-range variance cannot
  // honestly drop much below 1.
  CHECK(naive.P(0, 0) < 0.05);
  CHECK(ci.P(0, 0) > 0.4);
}
