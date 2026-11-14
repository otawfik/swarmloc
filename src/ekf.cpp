#include "swarmloc/ekf.hpp"

#include "swarmloc/fusion.hpp"

namespace swarmloc {

void Ekf::predict(const Vec3& accel_meas, double dt, const ImuNoise& noise) {
  const Vec3 a = accel_meas - bias();
  x.segment<3>(0) += vel() * dt + 0.5 * a * dt * dt;
  x.segment<3>(3) += a * dt;

  // Error dynamics for one step with the sample held constant:
  //   dp' = dp + dt dv - dt^2/2 (db + w)
  //   dv' = dv - dt (db + w)
  //   db' = db + w_b
  // w is the per-sample accelerometer noise, var = density^2 / dt.
  const Mat3 I = Mat3::Identity();
  Mat9 F = Mat9::Identity();
  F.block<3, 3>(0, 3) = dt * I;
  F.block<3, 3>(0, 6) = -0.5 * dt * dt * I;
  F.block<3, 3>(3, 6) = -dt * I;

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

  P = F * P * F.transpose() + Q;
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

UpdateInfo Ekf::update_range(const Vec3& anchor, const Mat3& anchor_cov, double z,
                             double range_var, RangeFusion fusion, double gate) {
  UpdateInfo info;
  const Vec3 d = pos() - anchor;
  const double dist = d.norm();
  if (dist < 1e-6) return info;  // direction undefined
  const Vec3 u = d / dist;

  Eigen::Matrix<double, 1, 9> H = Eigen::Matrix<double, 1, 9>::Zero();
  H.block<1, 3>(0, 0) = u.transpose();
  const double a = u.dot(pos_cov() * u);
  const double c = u.dot(anchor_cov * u);

  double omega = 1.0;
  double r_eff = c + range_var;
  if (fusion == RangeFusion::CI) {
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
