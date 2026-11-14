#pragma once

#include "swarmloc/types.hpp"

namespace swarmloc {

struct RefState {
  Vec3 p;
  Vec3 v;
};

// Back-and-forth flight between two waypoints with minimum-jerk segments:
// A -> B over [delay, T], B -> A over [T, 2T], and so on. At rest before `delay`.
struct ShuttleTrajectory {
  Vec3 a = Vec3::Zero();
  Vec3 b = Vec3::Zero();
  double segment_time = 20.0;
  double delay = 0.0;

  RefState at(double t) const;
};

}  // namespace swarmloc
