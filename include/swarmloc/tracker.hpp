#pragma once

#include "swarmloc/types.hpp"

namespace swarmloc {

// Constant-velocity track of a drone that is no longer believed, built only
// from ranges the trusted drones measure to it. State = [position, velocity].
struct RangeTrack {
  Vec6 x = Vec6::Zero();
  Mat6 P = Mat6::Identity();
  bool active = false;

  Vec3 pos() const { return x.segment<3>(0); }
  Vec3 vel() const { return x.segment<3>(3); }

  void init(const Vec3& p, const Vec3& v, const Vec3& pos_sigma, double vel_sigma) {
    x.segment<3>(0) = p;
    x.segment<3>(3) = v;
    P.setZero();
    P.block<3, 3>(0, 0) = pos_sigma.cwiseProduct(pos_sigma).asDiagonal();
    P.block<3, 3>(3, 3) = vel_sigma * vel_sigma * Mat3::Identity();
    active = true;
  }

  // White-acceleration process noise with density accel_sigma (m/s^2/sqrt(Hz)).
  void predict(double dt, double accel_sigma) {
    Mat6 F = Mat6::Identity();
    F.block<3, 3>(0, 3) = dt * Mat3::Identity();
    const double q = accel_sigma * accel_sigma;
    Mat6 Q = Mat6::Zero();
    Q.block<3, 3>(0, 0) = q * dt * dt * dt / 3.0 * Mat3::Identity();
    Q.block<3, 3>(0, 3) = q * dt * dt / 2.0 * Mat3::Identity();
    Q.block<3, 3>(3, 0) = q * dt * dt / 2.0 * Mat3::Identity();
    Q.block<3, 3>(3, 3) = q * dt * Mat3::Identity();
    x = F * x;
    P = F * P * F.transpose() + Q;
  }

  // Range from an observer at `anchor` whose own position covariance is anchor_cov.
  void update_range(const Vec3& anchor, const Mat3& anchor_cov, double z, double range_var) {
    const Vec3 d = pos() - anchor;
    const double dist = d.norm();
    if (dist < 1e-6) return;
    const Vec3 u = d / dist;
    Eigen::Matrix<double, 1, 6> H = Eigen::Matrix<double, 1, 6>::Zero();
    H.block<1, 3>(0, 0) = u.transpose();
    const double S = (H * P * H.transpose())(0, 0) + u.dot(anchor_cov * u) + range_var;
    const Vec6 K = P * H.transpose() / S;
    x += K * (z - dist);
    const Mat6 A = Mat6::Identity() - K * H;
    P = A * P * A.transpose() + K * (S - (H * P * H.transpose())(0, 0)) * K.transpose();
    P = 0.5 * (P + P.transpose()).eval();
  }
};

}  // namespace swarmloc
