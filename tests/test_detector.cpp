#include <catch2/catch_test_macros.hpp>

#include "swarmloc/detector.hpp"
#include "swarmloc/rng.hpp"
#include "swarmloc/sim.hpp"

using namespace swarmloc;

TEST_CASE("CUSUM detector flags a planted liar and no honest drone") {
  const int n = 6, liar = 2;
  Detector det(n, DetectorKind::Cusum, 4.0, 150.0, 40.0, 0);
  Rng rng(1);
  std::vector<int> declared;
  for (int epoch = 0; epoch < 300; ++epoch) {
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j < n; ++j) {
        if (i == j) continue;
        // Residual ~ N(0, S) for honest pairs; any pair involving the liar has
        // a 3-sigma bias from epoch 100 on.
        const double S = 0.25;
        double res = std::sqrt(S) * rng.normal();
        if ((i == liar || j == liar) && epoch >= 100) res += 3.0 * std::sqrt(S);
        det.observe(i, j, res, S);
      }
    }
    for (int d : det.tally(epoch)) declared.push_back(d);
  }
  REQUIRE(declared.size() == 1);
  CHECK(declared[0] == liar);
  CHECK(det.declared_time(liar) > 100);
  CHECK(det.declared_time(liar) < 140);
  // The liar accuses everyone, but one accusation is not a majority.
  for (int j = 0; j < n; ++j) {
    if (j != liar) CHECK(det.accusations(j) <= 1);
  }
  CHECK(det.accusations(liar) == n - 1);
  CHECK(det.trust(0, liar) == 0.0);
}

TEST_CASE("detector stays quiet on chi-square(1) residuals") {
  Detector det(6, DetectorKind::Cusum, 4.0, 150.0, 40.0, 0);
  Rng rng(2);
  for (int epoch = 0; epoch < 6000; ++epoch) {
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j)
        if (i != j) det.observe(i, j, rng.normal(), 1.0);
    REQUIRE(det.tally(epoch).empty());
  }
}

TEST_CASE("end to end: byzantine drone is declared, clean run declares nobody") {
  Config cfg;
  cfg.avoidance = Avoidance::Orca;
  cfg.detection = true;
  cfg.attacker = 4;
  cfg.attack = Attack::Byzantine;
  const RunResult bad = run_once(cfg, 42);
  CHECK(bad.attacker_declared);
  CHECK(bad.honest_declared == 0);
  CHECK(bad.attacker_declared_time > bad.attack_start);

  cfg.attack = Attack::None;
  const RunResult clean = run_once(cfg, 42);
  CHECK(clean.n_declared == 0);
}

TEST_CASE("end to end: GPS-spoofed drone is declared") {
  Config cfg;
  cfg.avoidance = Avoidance::Orca;
  cfg.detection = true;
  cfg.attacker = 1;
  cfg.attack = Attack::GpsSpoof;
  const RunResult r = run_once(cfg, 7);
  CHECK(r.attacker_declared);
  CHECK(r.honest_declared == 0);
}

TEST_CASE("end to end: constant-offset and replay liars are declared") {
  Config cfg;
  cfg.avoidance = Avoidance::Orca;
  cfg.detection = true;
  cfg.attacker = 2;
  cfg.attack = Attack::ByzBias;
  cfg.byz_bias = 8.0;
  const RunResult bias = run_once(cfg, 11);
  CHECK(bias.attacker_declared);
  CHECK(bias.honest_declared == 0);
  // A step is caught faster than the default 1 m/s ramp reaches the same size.
  CHECK(bias.attacker_declared_time - bias.attack_start < 3.0);

  cfg.attack = Attack::Replay;
  cfg.replay_delay = 3.0;
  const RunResult replay = run_once(cfg, 11);
  CHECK(replay.attacker_declared);
  CHECK(replay.honest_declared == 0);
}

TEST_CASE("an attack of zero size is the clean run, bit for bit") {
  Config cfg;
  cfg.avoidance = Avoidance::Orca;
  cfg.detection = true;
  const RunResult clean = run_once(cfg, 19);
  cfg.attack = Attack::ByzBias;
  cfg.byz_bias = 0.0;
  const RunResult zero_bias = run_once(cfg, 19);
  cfg.attack = Attack::Replay;
  cfg.replay_delay = 0.0;
  const RunResult zero_delay = run_once(cfg, 19);
  CHECK(zero_bias.sq_err_sum == clean.sq_err_sum);
  CHECK(zero_delay.sq_err_sum == clean.sq_err_sum);
  CHECK(zero_bias.n_declared == clean.n_declared);
  CHECK(zero_delay.n_declared == clean.n_declared);
  CHECK(zero_bias.min_separation == clean.min_separation);
  CHECK(zero_delay.min_separation == clean.min_separation);
}
