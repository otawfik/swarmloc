#include <catch2/catch_test_macros.hpp>

#include "swarmloc/experiment.hpp"
#include "swarmloc/rng.hpp"
#include "swarmloc/trajectory.hpp"

using namespace swarmloc;

TEST_CASE("RNG is reproducible and close to standard normal") {
  Rng a(9, 3), b(9, 3), c(9, 4);
  for (int i = 0; i < 10; ++i) REQUIRE(a.next() == b.next());
  CHECK(a.next() != c.next());
  Rng r(1);
  double s = 0, s2 = 0;
  const int n = 200000;
  for (int i = 0; i < n; ++i) {
    const double x = r.normal();
    s += x;
    s2 += x * x;
  }
  CHECK(std::abs(s / n) < 0.01);
  CHECK(std::abs(s2 / n - 1.0) < 0.01);
}

TEST_CASE("simulation is deterministic given a seed") {
  Config cfg;
  cfg.duration = 10.0;
  cfg.avoidance = Avoidance::Orca;
  cfg.attack = Attack::Byzantine;
  cfg.detection = true;
  const RunResult a = run_once(cfg, 123);
  const RunResult b = run_once(cfg, 123);
  const RunResult c = run_once(cfg, 124);
  CHECK(a.sq_err_sum == b.sq_err_sum);
  CHECK(a.min_separation == b.min_separation);
  CHECK(a.sq_err_sum != c.sq_err_sum);
}

TEST_CASE("run_many gives the same results whatever the thread count") {
  Config cfg;
  cfg.duration = 5.0;
  const auto one = run_many(cfg, 1, 8, 1);
  const auto many = run_many(cfg, 1, 8, 4);
  for (int i = 0; i < 8; ++i) CHECK(one[i].sq_err_sum == many[i].sq_err_sum);
}

TEST_CASE("GPS noise does not depend on which filter runs") {
  // Noise draws happen whether or not a fix is used, so solo and CI runs of one
  // seed see the same GPS samples and the same outliers.
  Config cfg;
  cfg.duration = 20.0;
  cfg.filter = FilterMode::Solo;
  const RunResult solo = run_once(cfg, 5);
  cfg.filter = FilterMode::CI;
  const RunResult ci = run_once(cfg, 5);
  CHECK(solo.gps_outliers == ci.gps_outliers);
  CHECK(solo.gps_valid == ci.gps_valid);
}

TEST_CASE("minimum-jerk shuttle hits its waypoints at rest") {
  ShuttleTrajectory t;
  t.a = Vec3(0, 0, 10);
  t.b = Vec3(20, 0, 10);
  t.segment_time = 10.0;
  t.delay = 1.0;
  CHECK((t.at(0.5).p - t.a).norm() < 1e-12);
  CHECK((t.at(10.0).p - t.b).norm() < 1e-9);
  CHECK(t.at(10.0).v.norm() < 1e-9);
  CHECK((t.at(20.0 - 1e-9).p - t.a).norm() < 1e-6);
  CHECK(t.at(5.5).v.x() > 0.0);
  CHECK(t.at(15.0).v.x() < 0.0);
}

TEST_CASE("config overrides parse and reject unknown keys") {
  Config cfg;
  CHECK(apply_override(cfg, "filter=naive"));
  CHECK(cfg.filter == FilterMode::Naive);
  CHECK(apply_override(cfg, "outage_count=3"));
  CHECK(cfg.outage_drones.size() == 3);
  CHECK(apply_override(cfg, "range_sigma=0.25"));
  CHECK(cfg.range_sigma == 0.25);
  CHECK_FALSE(apply_override(cfg, "nonsense=1"));
  CHECK_FALSE(apply_override(cfg, "range_sigma=abc"));
}
