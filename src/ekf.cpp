#include "swarmloc/ekf.hpp"

#include <cmath>

#include "swarmloc/fusion.hpp"

namespace swarmloc {

namespace {
// Largest tolerated ratio of second-order range bias to innovation sigma.
const double kLinearisationLimit = 0.3;
}  // namespace

RangeModel range_model(const Vec9& x, const Vec3& anchor) {
  RangeModel m;
  const Vec3 d = x.segment<3>(0) - anchor;
  m.dist = d.norm();
  if (m.dist >= 1e-6) m.H.block<1, 3>(0, 0) = (d / m.dist).transpose();
  return m;
}

Mat9 transition_matrix(double dt) {
  Mat9 F = Mat9::Identity();
  F.block<3, 3>(0, 3) = dt * Mat3::Identity();
  F.block<3, 3>(0, 6) = -0.5 * dt * dt * Mat3::Identity();
  F.block<3, 3>(3, 6) = -dt * Mat3::Identity();
  return F;
}

void Ekf::predict(const Vec3& accel_meas, double dt, const ImuNoise& noise) {
  const Vec3 a = accel_meas - bias();
  x.segment<3>(0) += vel() * dt + 0.5 * a * dt * dt;
  x.segment<3>(3) += a * dt;

  // Error dynamics for one step with the sample held constant:
  //   dp' = dp + dt dv - dt^2/2 (db + w)
  //   dv' = dv - dt (db + w)
  //   db' = db + w_b
  // w is the per-sample accelerometer noise, var = density^2 / dt.
  // P <- F P F^T with F = [I, dt I, -dt^2/2 I; 0, I, -dt I; 0, 0, I], written
  // out by blocks (cheaper than a dense 9x9 triple product at 100 Hz).
  const double h = 0.5 * dt * dt;
  Mat9 A = P;
  A.topRows<3>() += dt * P.middleRows<3>(3) - h * P.bottomRows<3>();
  A.middleRows<3>(3) -= dt * P.bottomRows<3>();
  P = A;
  P.leftCols<3>() += dt * A.middleCols<3>(3) - h * A.rightCols<3>();
  P.middleCols<3>(3) -= dt * A.rightCols<3>();

  const Mat3 I = Mat3::Identity();
  const double qa = noise.accel_density * noise.accel_density / dt;
  const double qb = noise.bias_walk_density * noise.bias_walk_density * dt;
  const double gp = 0.5 * dt * dt;
  const double gv = dt;
  Mat9 Q = Mat9::Zero();
  Q.block<3, 3>(0, 0) = qa * gp * gp * I;
  Q.block<3, 3>(0, 3) = qa * gp * gv * I;
  Q.block<3, 3>(3, 0) = qa * gp * gv * I;
  Q.block<3, 3>(3, 3) = qa * gv * gv * I;
  Q.block<3, 3>(6, 6) = qb * I;

  P += Q;
  P = 0.5 * (P + P.transpose()).eval();
}

UpdateInfo Ekf::update_position(const Vec3& z, const Vec3& sigma, double gate) {
  Eigen::Matrix<double, 3, 9> H = Eigen::Matrix<double, 3, 9>::Zero();
  H.block<3, 3>(0, 0) = Mat3::Identity();
  const Mat3 R = sigma.cwiseProduct(sigma).asDiagonal();
  const Vec3 innovation = z - pos();
  const auto step = kalman_step<9, 3>(P, H, innovation, R);
  UpdateInfo info;
  info.nis = step.nis;
  info.used = true;
  if (gate > 0.0 && step.nis > gate) return info;
  x += step.dx;
  P = step.P;
  info.accepted = true;
  return info;
}

UpdateInfo Ekf::update_range(const Vec3& anchor, const Mat3& anchor_cov, double z, double range_var,
                             RangeFusion fusion, double gate) {
  UpdateInfo info;
  const RangeModel model = range_model(x, anchor);
  const double dist = model.dist;
  if (dist < 1e-6) return info;  // direction undefined
  const Eigen::Matrix<double, 1, 9>& H = model.H;
  const Vec3 u = H.block<1, 3>(0, 0).transpose();
  const double a = u.dot(pos_cov() * u);
  const double c = u.dot(anchor_cov * u);

  // Linearisation guard. The first-order model ignores the term
  //   |d_perp|^2 / (2 dist),
  // whose mean is the cross-range variance over twice the distance. When that
  // is not small next to the innovation sigma (neighbour close, or either
  // estimate vague) the EKF update is biased, so the range is not used.
  const double cross_var = pos_cov().trace() + anchor_cov.trace() - a - c;
  const double second_order = cross_var / (2.0 * dist);
  if (second_order > kLinearisationLimit * std::sqrt(a + c + range_var)) return info;

  double omega = 1.0;
  double r_eff = c + range_var;
  if (fusion == RangeFusion::CI) {
    // Any w in (0, 1] gives a consistent update. The bound inflates the WHOLE
    // own covariance by 1/w, including velocity and bias, which one range
    // barely corrects, so w must be chosen on the full 9-state determinant.
    // Choosing it on the position block alone (n = 3) was tried: velocity and
    // bias variance then grow by 1/w at every range epoch and the filter
    // diverges (position RMSE in the kilometres over 100 runs).
    omega = ci_scalar_omega(a, c, range_var, 9);
    info.omega = omega;
    if (omega >= 1.0 && c > 0.0) return info;  // no information under the CI bound
    r_eff = (c > 0.0 ? c / (1.0 - omega) : 0.0) + range_var;
  }
  info.used = true;

  const Mat9 P_bound = P / omega;
  Eigen::Matrix<double, 1, 1> innovation;
  innovation(0) = z - dist;
  Eigen::Matrix<double, 1, 1> R;
  R(0, 0) = r_eff;
  const auto step = kalman_step<9, 1>(P_bound, H, innovation, R);
  info.nis = step.nis;
  info.S = step.S(0, 0);
  if (gate > 0.0 && step.nis > gate) return info;
  x += step.dx;
  P = step.P;
  info.accepted = true;
  return info;
}

}  // namespace swarmloc
