#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "swarmloc/avoidance.hpp"

using namespace swarmloc;
using Catch::Approx;

TEST_CASE("closest point of approach") {
  // Other at (10, 1, 0) closing along -x at 2 m/s: CPA after 5 s, at 1 m.
  const Cpa c = closest_approach(Vec3(10, 1, 0), Vec3(-2, 0, 0), 10.0);
  CHECK(c.t == Approx(5.0));
  CHECK(c.dist == Approx(1.0));
  // Diverging: the CPA is now.
  const Cpa d = closest_approach(Vec3(10, 0, 0), Vec3(1, 0, 0), 10.0);
  CHECK(d.t == 0.0);
  CHECK(d.dist == Approx(10.0));
  // The horizon cuts it short.
  const Cpa e = closest_approach(Vec3(100, 0, 0), Vec3(-1, 0, 0), 4.0);
  CHECK(e.dist == Approx(96.0));
}

TEST_CASE("half-space projection is exact for one and two planes") {
  std::vector<HalfSpace> planes = {{Vec3(0, 0, 1), Vec3(0, 0, 1)}};  // v_z >= 1
  bool feasible = false;
  Vec3 v = closest_in_half_spaces(Vec3(3, 4, 0), planes, &feasible);
  CHECK(feasible);
  CHECK((v - Vec3(3, 4, 1)).norm() < 1e-12);
  planes.push_back({Vec3(1, 0, 0), Vec3(1, 0, 0)});  // v_x >= 1
  v = closest_in_half_spaces(Vec3(0, 4, 0), planes, &feasible);
  CHECK((v - Vec3(1, 4, 1)).norm() < 1e-12);
  // Contradictory planes (x >= 1 and x <= -1) are relaxed equally.
  planes = {{Vec3(1, 0, 0), Vec3(1, 0, 0)}, {Vec3(-1, 0, 0), Vec3(-1, 0, 0)}};
  v = closest_in_half_spaces(Vec3(0, 0, 0), planes, &feasible);
  CHECK_FALSE(feasible);
  CHECK(v.x() == Approx(0.0).margin(1e-6));
}

TEST_CASE("ORCA: two head-on drones keep the protected distance") {
  AvoidParams params;
  params.protect_dist = 3.0;
  params.horizon = 4.0;
  params.v_max = 8.0;
  params.step = 0.05;
  Vec3 pa(-20, 0.1, 0), pb(20, -0.1, 0);
  Vec3 va(5, 0, 0), vb(-5, 0, 0);
  double min_d = 1e9;
  for (int k = 0; k < 400; ++k) {
    const Neighbor na{pb, vb, 0.0, 0.5, 1};
    const Neighbor nb{pa, va, 0.0, 0.5, 0};
    const Vec3 new_va = orca_velocity(pa, va, Vec3(5, 0, 0), {na}, params);
    const Vec3 new_vb = orca_velocity(pb, vb, Vec3(-5, 0, 0), {nb}, params);
    va = new_va;
    vb = new_vb;
    pa += va * params.step;
    pb += vb * params.step;
    min_d = std::min(min_d, (pa - pb).norm());
  }
  CHECK(min_d >= 3.0 - 0.05);
  CHECK(pa.x() > 15.0);  // and they still get past each other
  CHECK(pb.x() < -15.0);
}

TEST_CASE("ORCA leaves velocity alone when nothing is in the way") {
  AvoidParams params;
  const Neighbor far{Vec3(0, 50, 0), Vec3::Zero(), 0.0, 0.5, 1};
  const Vec3 v = orca_velocity(Vec3::Zero(), Vec3(3, 0, 0), Vec3(3, 0, 0), {far}, params);
  CHECK((v - Vec3(3, 0, 0)).norm() < 1e-9);
}

TEST_CASE("uncertainty margin widens the protected distance") {
  AvoidParams params;
  params.protect_dist = 3.0;
  // Neighbour parked 4 m beside a straight pass: fine at 3 m, not at 3 + 2 m.
  Neighbor nb{Vec3(10, 4, 0), Vec3::Zero(), 0.0, 1.0, 1};
  Vec3 v = orca_velocity(Vec3::Zero(), Vec3(4, 0, 0), Vec3(4, 0, 0), {nb}, params);
  CHECK((v - Vec3(4, 0, 0)).norm() < 1e-9);
  nb.extra_dist = 2.0;
  v = orca_velocity(Vec3::Zero(), Vec3(4, 0, 0), Vec3(4, 0, 0), {nb}, params);
  CHECK((v - Vec3(4, 0, 0)).norm() > 0.1);
}

TEST_CASE("simple rule: higher drone climbs, lower drone descends") {
  AvoidParams params;
  const Neighbor below{Vec3(10, 0, -1), Vec3(-4, 0, 0), 0.0, 0.5, 1};
  const Neighbor above{Vec3(10, 0, 1), Vec3(-4, 0, 0), 0.0, 0.5, 1};
  const Vec3 up =
      simple_rule_velocity(0, Vec3::Zero(), Vec3(4, 0, 0), Vec3(4, 0, 0), {below}, params);
  const Vec3 down =
      simple_rule_velocity(0, Vec3::Zero(), Vec3(4, 0, 0), Vec3(4, 0, 0), {above}, params);
  CHECK(up.z() == Approx(params.climb_rate));
  CHECK(down.z() == Approx(-params.climb_rate));
  CHECK(up.x() == Approx(4.0));
}
