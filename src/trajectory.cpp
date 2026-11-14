#include "swarmloc/trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace swarmloc {

RefState ShuttleTrajectory::at(double t) const {
  const int seg = static_cast<int>(std::floor(t / segment_time));
  const double t0 = seg * segment_time + (seg == 0 ? delay : 0.0);
  const double span = (seg + 1) * segment_time - t0;
  const double tau = std::clamp((t - t0) / span, 0.0, 1.0);
  // Minimum-jerk profile: s = 10 tau^3 - 15 tau^4 + 6 tau^5.
  const double s = tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau));
  const double ds = 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau) / span;
  const Vec3& from = (seg % 2 == 0) ? a : b;
  const Vec3& to = (seg % 2 == 0) ? b : a;
  return {from + s * (to - from), ds * (to - from)};
}

}  // namespace swarmloc
