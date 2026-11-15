#include "swarmloc/fusion.hpp"

#include <cmath>
#include <limits>

namespace swarmloc {

namespace {

// Minimise a 1-D function on [lo, hi]: coarse grid to pick the basin, then
// golden-section refinement. The objectives here are smooth and cheap.
template <typename F>
double minimise_1d(F&& f, double lo, double hi) {
  const int grid = 48;
  double best_x = lo;
  double best_f = f(lo);
  for (int i = 1; i <= grid; ++i) {
    const double x = lo + (hi - lo) * i / grid;
    const double fx = f(x);
    if (fx < best_f) {
      best_f = fx;
      best_x = x;
    }
  }
  const double step = (hi - lo) / grid;
  double a = std::max(lo, best_x - step);
  double b = std::min(hi, best_x + step);
  const double phi = 0.6180339887498949;
  double x1 = b - phi * (b - a);
  double x2 = a + phi * (b - a);
  double f1 = f(x1);
  double f2 = f(x2);
  for (int i = 0; i < 40; ++i) {
    if (f1 < f2) {
      b = x2;
      x2 = x1;
      f2 = f1;
      x1 = b - phi * (b - a);
      f1 = f(x1);
    } else {
      a = x1;
      x1 = x2;
      f1 = f2;
      x2 = a + phi * (b - a);
      f2 = f(x2);
    }
  }
  const double xm = 0.5 * (a + b);
  return f(xm) <= best_f ? xm : best_x;
}

}  // namespace

Fused naive_fuse(const Vec3& xa, const Mat3& Pa, const Vec3& xb, const Mat3& Pb) {
  const Mat3 Ia = Pa.inverse();
  const Mat3 Ib = Pb.inverse();
  Fused out;
  out.P = (Ia + Ib).inverse();
  out.P = 0.5 * (out.P + out.P.transpose()).eval();
  out.x = out.P * (Ia * xa + Ib * xb);
  return out;
}

Fused ci_fuse(const Vec3& xa, const Mat3& Pa, const Vec3& xb, const Mat3& Pb) {
  const Mat3 Ia = Pa.inverse();
  const Mat3 Ib = Pb.inverse();
  // Minimising det(P) is maximising det of the information matrix.
  auto neg_logdet_info = [&](double w) {
    const double d = (w * Ia + (1.0 - w) * Ib).determinant();
    return d > 0.0 ? -std::log(d) : std::numeric_limits<double>::infinity();
  };
  Fused out;
  out.omega = minimise_1d(neg_logdet_info, 0.0, 1.0);
  const double w = out.omega;
  out.P = (w * Ia + (1.0 - w) * Ib).inverse();
  out.P = 0.5 * (out.P + out.P.transpose()).eval();
  out.x = out.P * (w * Ia * xa + (1.0 - w) * Ib * xb);
  return out;
}

double ci_scalar_objective(double w, double a, double c, double r, int n) {
  if (w >= 1.0) {
    // c > 0: neighbour term is infinite, no information. c == 0: plain update.
    return c > 0.0 ? 0.0 : std::log(r / (a + r));
  }
  const double reff = c / (1.0 - w) + r;
  return -n * std::log(w) + std::log(reff) - std::log(a / w + reff);
}

double ci_scalar_omega(double a, double c, double r, int n) {
  if (c <= 0.0) return 1.0;  // a perfectly known anchor needs no inflation
  // Minimise det(P+)/det(P_i) itself (same minimiser as its log, no log calls):
  //   ratio(w) = reff / (w^n (a/w + reff)),  reff = c/(1-w) + r,  ratio(1) = 1.
  auto ratio = [&](double w) {
    if (w >= 1.0) return 1.0;
    const double reff = c / (1.0 - w) + r;
    double wn = 1.0;
    for (int i = 0; i < n; ++i) wn *= w;
    return reff / (wn * (a / w + reff));
  };
  const double w = minimise_1d(ratio, 0.02, 1.0);
  // Only use the measurement if it shrinks the determinant at all.
  return ratio(w) < 1.0 - 1e-9 ? w : 1.0;
}

}  // namespace swarmloc
