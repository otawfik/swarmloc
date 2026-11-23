#pragma once

#include <limits>

#include "swarmloc/types.hpp"

namespace swarmloc {

struct ImuNoise {
  double accel_density = 0.02;       // m/s^2/sqrt(Hz), white accelerometer noise
  double bias_walk_density = 0.005;  // m/s^3/sqrt(Hz), bias random walk
};

enum class RangeFusion { Naive, CI };

struct UpdateInfo {
  double nis = std::numeric_limits<double>::quiet_NaN();  // normalised innovation squared
  double S = 0.0;         // innovation variance (scalar updates only)
  double omega = 1.0;     // CI weight (range updates only)
  bool used = false;      // CI decided the measurement carries information
  bool accepted = false;  // passed the chi-square gate and was applied
};

// One Kalman measurement step in Joseph form. Returned P is symmetrised.
template <int N, int M>
struct KalmanStep {
  Eigen::Matrix<double, N, 1> dx;
  Eigen::Matrix<double, N, N> P;
  Eigen::Matrix<double, M, M> S;
  double nis;
};

template <int N, int M>
KalmanStep<N, M> kalman_step(const Eigen::Matrix<double, N, N>& P,
                             const Eigen::Matrix<double, M, N>& H,
                             const Eigen::Matrix<double, M, 1>& innovation,
                             const Eigen::Matrix<double, M, M>& R) {
  KalmanStep<N, M> out;
  const Eigen::Matrix<double, N, M> PHt = P.lazyProduct(H.transpose());
  out.S = H.lazyProduct(PHt) + R;
  const Eigen::Matrix<double, M, M> S_inv = out.S.inverse();
  const Eigen::Matrix<double, N, M> K = PHt.lazyProduct(S_inv);
  out.dx = K * innovation;
  out.nis = innovation.dot(S_inv * innovation);
  const Eigen::Matrix<double, N, N> A = Eigen::Matrix<double, N, N>::Identity() - K.lazyProduct(H);
  // lazyProduct keeps these small fixed-size products inline (no BLAS-style path).
  const Eigen::Matrix<double, N, N> AP = A.lazyProduct(P);
  out.P = AP.lazyProduct(A.transpose()) + (K * R).lazyProduct(K.transpose());
  out.P = 0.5 * (out.P + out.P.transpose()).eval();
  return out;
}

// Range measurement model h(x) = |p - anchor| and its Jacobian with respect to
// the 9-state x (only the position block is non-zero: the unit line of sight).
struct RangeModel {
  double dist = 0.0;
  Eigen::Matrix<double, 1, 9> H = Eigen::Matrix<double, 1, 9>::Zero();
};
RangeModel range_model(const Vec9& x, const Vec3& anchor);

// State transition matrix of Ekf::predict over dt (the propagation is linear
// in the state, so this is exact, not a linearisation).
Mat9 transition_matrix(double dt);

// Per-drone filter. State x = [position(3), velocity(3), accelerometer bias(3)]
// in a fixed world frame. The accelerometer is assumed to be resolved in the
// world frame already (attitude is not estimated here), which makes the
// propagation linear; the range update is the nonlinear part.
class Ekf {
 public:
  Vec9 x = Vec9::Zero();
  Mat9 P = Mat9::Identity();

  Vec3 pos() const { return x.segment<3>(0); }
  Vec3 vel() const { return x.segment<3>(3); }
  Vec3 bias() const { return x.segment<3>(6); }
  Mat3 pos_cov() const { return P.block<3, 3>(0, 0); }

  // Propagate over dt with one accelerometer sample held constant.
  void predict(const Vec3& accel_meas, double dt, const ImuNoise& noise);

  // GPS position fix with diagonal noise. gate <= 0 disables the gate.
  UpdateInfo update_position(const Vec3& z, const Vec3& sigma, double gate);

  // Range to a neighbour whose position estimate (anchor, anchor_cov) was
  // received over the radio. Naive: treats the neighbour's error as
  // independent of ours. CI: bounds the unknown cross-covariance.
  UpdateInfo update_range(const Vec3& anchor, const Mat3& anchor_cov, double z, double range_var,
                          RangeFusion fusion, double gate);
};

}  // namespace swarmloc
