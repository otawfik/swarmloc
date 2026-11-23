#include "swarmloc/config.hpp"

#include <cstdlib>

namespace swarmloc {

const char* to_string(FilterMode m) {
  switch (m) {
    case FilterMode::Solo:
      return "solo";
    case FilterMode::Naive:
      return "naive";
    case FilterMode::CI:
      return "ci";
  }
  return "?";
}
const char* to_string(Attack a) {
  switch (a) {
    case Attack::None:
      return "none";
    case Attack::GpsSpoof:
      return "gps_spoof";
    case Attack::Byzantine:
      return "byzantine";
    case Attack::ByzBias:
      return "byz_bias";
    case Attack::Replay:
      return "replay";
  }
  return "?";
}
const char* to_string(Avoidance a) {
  switch (a) {
    case Avoidance::None:
      return "none";
    case Avoidance::Simple:
      return "simple";
    case Avoidance::Orca:
      return "orca";
  }
  return "?";
}
const char* to_string(PosSource s) { return s == PosSource::Truth ? "truth" : "estimated"; }
const char* to_string(DetectorKind d) { return d == DetectorKind::Cusum ? "cusum" : "chi2"; }

bool apply_override(Config& cfg, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string key = kv.substr(0, eq);
  const std::string val = kv.substr(eq + 1);
  char* end = nullptr;
  const double num = std::strtod(val.c_str(), &end);
  const bool is_num = end != val.c_str() && *end == '\0';

  auto set_num = [&](double& field) {
    if (is_num) field = num;
    return is_num;
  };
  auto set_int = [&](int& field) {
    if (is_num) field = static_cast<int>(num);
    return is_num;
  };
  auto set_bool = [&](bool& field) {
    if (val == "1" || val == "true" || val == "on") return field = true, true;
    if (val == "0" || val == "false" || val == "off") return field = false, true;
    return false;
  };

  if (key == "n_drones") return set_int(cfg.n_drones);
  if (key == "duration") return set_num(cfg.duration);
  if (key == "accel_noise_density") return set_num(cfg.accel_noise_density);
  if (key == "bias_walk_density") return set_num(cfg.bias_walk_density);
  if (key == "gps_sigma_h") return set_num(cfg.gps_sigma_h);
  if (key == "gps_sigma_v") return set_num(cfg.gps_sigma_v);
  if (key == "gps_outlier_prob") return set_num(cfg.gps_outlier_prob);
  if (key == "gps_dropout_prob") return set_num(cfg.gps_dropout_prob);
  if (key == "outage_start") return set_num(cfg.outage_start);
  if (key == "outage_end") return set_num(cfg.outage_end);
  if (key == "outage_count") {
    if (!is_num) return false;
    cfg.outage_drones.clear();
    for (int d = 0; d < static_cast<int>(num); ++d) cfg.outage_drones.push_back(d);
    return true;
  }
  if (key == "gps_reset_after") return set_int(cfg.gps_reset_after);
  if (key == "gate_prob") return set_num(cfg.gate_prob);
  if (key == "range_sigma") return set_num(cfg.range_sigma);
  if (key == "range_max") return set_num(cfg.range_max);
  if (key == "protect_dist") return set_num(cfg.protect_dist);
  if (key == "avoid_horizon") return set_num(cfg.avoid_horizon);
  if (key == "margin_sigma") return set_num(cfg.margin_sigma);
  if (key == "attacker") return set_int(cfg.attacker);
  if (key == "spoof_rate") return set_num(cfg.spoof_rate);
  if (key == "byz_rate") return set_num(cfg.byz_rate);
  if (key == "byz_max") return set_num(cfg.byz_max);
  if (key == "byz_bias") return set_num(cfg.byz_bias);
  if (key == "replay_delay") return set_num(cfg.replay_delay);
  if (key == "arena_radius") return set_num(cfg.arena_radius);
  if (key == "cusum_k") return set_num(cfg.cusum_k);
  if (key == "cusum_h") return set_num(cfg.cusum_h);
  if (key == "chi2_thresh") return set_num(cfg.chi2_thresh);
  if (key == "detection") return set_bool(cfg.detection);
  if (key == "self_recovery") return set_bool(cfg.self_recovery);
  if (key == "filter") {
    if (val == "solo") return cfg.filter = FilterMode::Solo, true;
    if (val == "naive") return cfg.filter = FilterMode::Naive, true;
    if (val == "ci") return cfg.filter = FilterMode::CI, true;
    return false;
  }
  if (key == "attack") {
    if (val == "none") return cfg.attack = Attack::None, true;
    if (val == "gps_spoof") return cfg.attack = Attack::GpsSpoof, true;
    if (val == "byzantine") return cfg.attack = Attack::Byzantine, true;
    if (val == "byz_bias") return cfg.attack = Attack::ByzBias, true;
    if (val == "replay") return cfg.attack = Attack::Replay, true;
    return false;
  }
  if (key == "avoidance") {
    if (val == "none") return cfg.avoidance = Avoidance::None, true;
    if (val == "simple") return cfg.avoidance = Avoidance::Simple, true;
    if (val == "orca") return cfg.avoidance = Avoidance::Orca, true;
    return false;
  }
  if (key == "avoid_source") {
    if (val == "estimated") return cfg.avoid_source = PosSource::Estimated, true;
    if (val == "truth") return cfg.avoid_source = PosSource::Truth, true;
    return false;
  }
  if (key == "detector") {
    if (val == "cusum") return cfg.detector = DetectorKind::Cusum, true;
    if (val == "chi2") return cfg.detector = DetectorKind::Chi2, true;
    return false;
  }
  return false;
}

}  // namespace swarmloc
