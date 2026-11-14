#pragma once

#include <vector>

#include "swarmloc/types.hpp"

namespace swarmloc {

// What a drone believes about one neighbour when it plans.
struct Neighbor {
  Vec3 p = Vec3::Zero();
  Vec3 v = Vec3::Zero();
  double extra_dist = 0.0;      // added to the protected distance (uncertainty margin)
  double responsibility = 0.5;  // share of the avoidance this drone takes (1 = all of it)
  int id = 0;
};

struct AvoidParams {
  double protect_dist = 3.0;  // m, centre-to-centre separation to keep
  double horizon = 4.0;       // s
  double v_max = 8.0;         // m/s
  double step = 0.05;         // s, guidance period (used when already inside protect_dist)
  double climb_rate = 2.0;    // m/s, simple rule only
};

// Closest point of approach within [0, horizon] for relative position dp
// (other - self) and relative velocity dv (other - self).
struct Cpa {
  double t;
  double dist;
};
Cpa closest_approach(const Vec3& dp, const Vec3& dv, double horizon);

// Simple rule: if a neighbour's predicted closest approach is inside the
// protected distance, the higher drone climbs and the lower one descends
// (ties broken by id). Horizontal motion is left alone.
Vec3 simple_rule_velocity(int self_id, const Vec3& p, const Vec3& v, const Vec3& v_pref,
                          const std::vector<Neighbor>& neighbors, const AvoidParams& params);

// A half-space of permitted velocities: (v - point) . normal >= 0.
struct HalfSpace {
  Vec3 point;
  Vec3 normal;
};

// ORCA half-space induced by one neighbour (van den Berg et al. 2011, 3-D form).
HalfSpace orca_half_space(const Vec3& p, const Vec3& v, const Neighbor& nb,
                          const AvoidParams& params);

// Velocity closest to v_pref inside every half-space. Exact for the small
// constraint counts used here (active-set enumeration). If the half-spaces
// have no common point, all are relaxed by the smallest equal amount that
// makes them feasible. `feasible` reports whether relaxation was needed.
Vec3 closest_in_half_spaces(const Vec3& v_pref, const std::vector<HalfSpace>& planes,
                            bool* feasible = nullptr);

// ORCA-style velocity: one half-space per neighbour, then the projection above,
// then a speed clamp.
Vec3 orca_velocity(const Vec3& p, const Vec3& v, const Vec3& v_pref,
                   const std::vector<Neighbor>& neighbors, const AvoidParams& params);

}  // namespace swarmloc
