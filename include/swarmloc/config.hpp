#pragma once

#include <string>
#include <vector>

namespace swarmloc {

enum class FilterMode { Solo, Naive, CI };
// GpsSpoof: the drone's GPS is pulled away; it reports the wrong position in good faith.
// Byzantine: broadcast displaced by a lie that grows linearly up to a cap (drift).
// ByzBias:   broadcast displaced by a constant offset from the onset (step bias).
// Replay:    broadcast is the drone's own honest broadcast from `replay_delay` seconds ago.
enum class Attack { None, GpsSpoof, Byzantine, ByzBias, Replay };

// True for the attacks in which the drone itself falsifies what it broadcasts.
inline bool falsifies_broadcast(Attack a) {
  return a == Attack::Byzantine || a == Attack::ByzBias || a == Attack::Replay;
}
enum class Avoidance { None, Simple, Orca };
enum class PosSource { Estimated, Truth };
enum class DetectorKind { Cusum, Chi2 };

const char* to_string(FilterMode m);
const char* to_string(Attack a);
const char* to_string(Avoidance a);
const char* to_string(PosSource s);
const char* to_string(DetectorKind d);

struct Config {
  // --- timing ---
  int n_drones = 6;
  double duration = 60.0;  // s
  double dt = 0.01;        // s, IMU / dynamics step (100 Hz)
  int gps_div = 20;        // GPS every 20 steps (5 Hz)
  int range_div = 10;      // ranging + broadcast every 10 steps (10 Hz)
  int control_div = 5;     // guidance / avoidance every 5 steps (20 Hz)
  int log_div = 10;        // metrics sampled every 10 steps (10 Hz)

  // --- IMU ---
  double accel_noise_density = 0.02;  // m/s^2/sqrt(Hz)
  double bias_walk_density = 0.005;   // m/s^3/sqrt(Hz)
  double bias_init_sigma = 0.1;       // m/s^2, turn-on bias

  // --- GPS ---
  double gps_sigma_h = 1.0;  // m
  double gps_sigma_v = 1.5;  // m
  double gps_outlier_prob = 0.01;
  double gps_outlier_min = 10.0;   // m
  double gps_outlier_max = 40.0;   // m
  double gps_dropout_prob = 0.5;   // chance each drone gets one random dropout window
  double gps_dropout_min = 3.0;    // s
  double gps_dropout_max = 8.0;    // s
  std::vector<int> outage_drones;  // forced outage for these drones...
  double outage_start = 20.0;      // ...from here
  double outage_end = 50.0;        // ...to here

  // --- inter-drone ranging ---
  double range_sigma = 0.10;  // m
  double range_max = 200.0;   // m

  // --- filter ---
  FilterMode filter = FilterMode::CI;
  int gps_reset_after = 5;   // consecutive gated-out GPS fixes before a position reset (0: never)
  double gate_prob = 0.999;  // chi-square gate keeps this fraction of valid measurements
  double init_pos_sigma = 1.0;
  double init_vel_sigma = 0.2;

  // --- planned trajectories: drones swap sides of a circle, repeatedly ---
  double arena_radius = 30.0;
  double altitude = 20.0;
  double alt_jitter = 1.0;
  double waypoint_jitter = 2.0;
  double segment_time = 20.0;
  double start_delay_max = 2.0;

  // --- guidance ---
  double kp = 1.0;          // 1/s, position error -> velocity
  double kv = 3.0;          // 1/s, velocity error -> acceleration
  double v_max = 8.0;       // m/s
  double a_max = 6.0;       // m/s^2
  double gust_sigma = 0.3;  // m/s^2, unmodelled acceleration (Ornstein-Uhlenbeck)
  double gust_tau = 2.0;    // s

  // --- collision bookkeeping (true positions) ---
  double collision_dist = 0.8;  // m, centre to centre
  double near_miss_dist = 2.0;  // m

  // --- avoidance ---
  Avoidance avoidance = Avoidance::None;
  PosSource avoid_source = PosSource::Estimated;
  double protect_dist = 3.0;   // m, separation the avoidance tries to keep
  double avoid_horizon = 4.0;  // s
  double sense_range = 30.0;   // m
  double margin_sigma = 0.0;   // extra separation = this * combined 1-sigma position uncertainty
  double simple_climb = 2.0;   // m/s, vertical rate of the simple rule

  // --- compromised drone ---
  Attack attack = Attack::None;
  int attacker = -1;  // -1: chosen at random per seed
  double attack_start_min = 15.0;
  double attack_start_max = 25.0;
  double spoof_rate = 0.3;    // m/s, how fast the spoofed GPS position walks away
  double byz_rate = 1.0;      // m/s, how fast the broadcast lie grows
  double byz_max = 12.0;      // m, cap on the broadcast lie
  double byz_bias = 5.0;      // m, constant broadcast offset (ByzBias)
  double replay_delay = 2.0;  // s, age of the broadcast that is replayed (Replay)

  // --- detection ---
  bool detection = false;
  DetectorKind detector = DetectorKind::Cusum;
  double cusum_k = 4.0;       // reference value on the normalised squared residual
  double cusum_h = 150.0;     // alarm threshold (calibrated on clean runs, see README)
  double chi2_thresh = 16.0;  // single-sample alternative (calibrated the same way)
  int votes_needed = 0;       // 0: strict majority of the other drones
  bool self_recovery = true;  // a declared (non-malicious) drone drops GPS and re-localises

  bool record_series = false;  // keep per-epoch NEES/NIS/error series in the result
};

// Apply a "key=value" override. Returns false for an unknown key or bad value.
bool apply_override(Config& cfg, const std::string& key_value);

}  // namespace swarmloc
