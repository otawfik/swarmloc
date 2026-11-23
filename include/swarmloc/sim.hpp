#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "swarmloc/config.hpp"
#include "swarmloc/detector.hpp"
#include "swarmloc/ekf.hpp"
#include "swarmloc/rng.hpp"
#include "swarmloc/tracker.hpp"
#include "swarmloc/trajectory.hpp"
#include "swarmloc/types.hpp"

namespace swarmloc {

struct RunResult {
  int n_drones = 0;
  // --- estimation error (all drones, every log epoch) ---
  double sq_err_sum = 0.0;
  long err_count = 0;
  // drones in the forced outage, inside the outage window
  double sq_err_outage_sum = 0.0;
  long err_outage_count = 0;

  // --- per-epoch series, filled only if Config::record_series ---
  int n_log = 0, n_gps = 0, n_range = 0;
  std::vector<float> pos_err;    // [log * n + drone], |p_est - p_true|
  std::vector<float> sigma_pos;  // [log * n + drone], sqrt(trace(P_pos))
  std::vector<float> nees9;      // [log * n + drone], full-state NEES
  std::vector<float> nees3;      // [log * n + drone], position NEES
  std::vector<float> gps_nis;    // [gps epoch * n + drone], NaN where there was no valid fix
  std::vector<float> range_nis;  // [range epoch * n * n + i * n + j], NaN where unused

  // --- GPS gate ---
  int gps_outliers = 0, gps_outliers_rejected = 0;
  int gps_valid = 0, gps_valid_rejected = 0;
  int gps_resets = 0;  // gate lockout recoveries

  // --- separation (true positions) ---
  int collisions = 0;
  int near_misses = 0;
  double min_separation = std::numeric_limits<double>::infinity();

  // --- compromised drone ---
  int attacker = -1;  // drawn every run, used only if Config::attack != None
  double attack_start = -1.0;
  int n_declared = 0;
  bool attacker_declared = false;
  double attacker_declared_time = -1.0;
  int honest_declared = 0;
  // honest drones (everyone but `attacker`), from attack_start to the end
  double honest_sq_err_sum = 0.0;
  long honest_err_count = 0;
  double honest_max_err = 0.0;
  double attacker_dev_end = 0.0;  // attacker's true distance from its planned position at the end
  double track_sq_err_sum = 0.0;  // range-only track of the declared attacker vs truth
  long track_count = 0;
};

class Simulation {
 public:
  Simulation(const Config& cfg, std::uint64_t seed);

  void step();
  bool done() const { return k_ >= n_steps_; }
  double time() const { return k_ * cfg_.dt; }
  RunResult finish();

  // Read-only views for tests and the replay trace.
  int n() const { return cfg_.n_drones; }
  const Vec3& true_pos(int d) const { return drones_[d].p; }
  const Vec3& true_vel(int d) const { return drones_[d].v; }
  const Ekf& ekf(int d) const { return drones_[d].ekf; }
  const Vec3& broadcast_pos(int d) const { return drones_[d].bc_p; }
  const Detector* detector() const { return detector_.get(); }
  const RangeTrack& track(int d) const { return tracks_[d]; }
  int attacker() const { return attacker_; }
  double attack_start() const { return attack_start_; }
  bool attack_active() const { return cfg_.attack != Attack::None && time() >= attack_start_; }
  RefState reference(int d, double t) const { return drones_[d].traj.at(t); }
  const RunResult& partial_result() const { return res_; }

 private:
  struct Drone {
    Vec3 p, v, bias, gust;
    Ekf ekf;
    Rng rng_imu, rng_gps;
    ShuttleTrajectory traj;
    double drop_start = -1.0, drop_end = -1.0;
    bool forced_outage = false;
    bool gps_disabled = false;
    int gps_rejects = 0;  // consecutive GPS fixes rejected by the gate
    Vec3 v_cmd = Vec3::Zero();
    Vec3 bc_p = Vec3::Zero(), bc_v = Vec3::Zero();
    Mat3 bc_P = Mat3::Identity();
    double bc_t = 0.0;
  };
  struct Broadcast {
    Vec3 p, v;
    Mat3 P;
  };
  struct PairState {
    bool in_encounter = false;
    double min_d = 0.0;
  };

  bool gps_available(const Drone& d, double t) const;
  bool distrusts(int i, int j) const;
  void gps_epoch(double t);
  void range_epoch(double t);
  void log_epoch(double t);
  void control_epoch(double t);
  void dynamics();
  void separation_check();
  void close_encounter(PairState& ps);

  Config cfg_;
  ImuNoise imu_noise_;
  int n_steps_ = 0;
  int k_ = 0;
  double gate3_ = 0.0, gate1_ = 0.0;
  std::vector<Drone> drones_;
  std::vector<PairState> pairs_;
  std::vector<double> ranges_;  // latest range for each pair, NaN if out of reach
  std::vector<RangeTrack> tracks_;
  std::unique_ptr<Detector> detector_;
  std::vector<Broadcast> replay_log_;  // attacker's honest broadcasts (Replay only)
  Rng rng_range_;
  int attacker_ = -1;
  double attack_start_ = -1.0;
  Vec3 attack_dir_ = Vec3::UnitX();
  RunResult res_;
};

RunResult run_once(const Config& cfg, std::uint64_t seed);

}  // namespace swarmloc
