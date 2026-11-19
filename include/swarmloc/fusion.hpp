#pragma once

#include "swarmloc/types.hpp"

namespace swarmloc {

// Fusion of two estimates of the same 3-vector.
struct Fused {
  Vec3 x;
  Mat3 P;
  double omega = 0.5;  // CI weight on the first estimate (unused by naive fusion)
};

// Naive fusion: assumes the two errors are independent.
//   P^-1 = Pa^-1 + Pb^-1,  x = P (Pa^-1 xa + Pb^-1 xb)
Fused naive_fuse(const Vec3& xa, const Mat3& Pa, const Vec3& xb, const Mat3& Pb);

// Covariance intersection (Julier & Uhlmann 1997): consistent for ANY
// cross-covariance between the two errors.
//   P^-1 = w Pa^-1 + (1-w) Pb^-1,  x = P (w Pa^-1 xa + (1-w) Pb^-1 xb)
// w in [0,1] minimises det(P).
Fused ci_fuse(const Vec3& xa, const Mat3& Pa, const Vec3& xb, const Mat3& Pb);

// CI weight for a scalar measurement z = h_i x_i + h_j x_j + v whose two state
// blocks have unknown cross-covariance.
//   a = h_i P_i h_i^T   (own-state variance seen through the measurement)
//   c = h_j P_j h_j^T   (neighbour's variance seen through the measurement)
//   r = var(v), independent of both
//   n = dimension of the block whose determinant is minimised (the update
//       of an n-dim block with one scalar measurement)
// The joint covariance is bounded by blkdiag(P_i / w, P_j / (1-w)). A Kalman
// update against that bound has
//   det(P+) = w^-n det(P_i) (c/(1-w) + r) / (a/w + c/(1-w) + r),
// and this returns the w in (0,1] minimising it. w = 1 means "do not use the
// measurement" (when c > 0) because the neighbour term is inflated to infinity.
double ci_scalar_omega(double a, double c, double r, int n);

// log det(P+) - log det(P_i) for the expression above.
double ci_scalar_objective(double w, double a, double c, double r, int n);

}  // namespace swarmloc
