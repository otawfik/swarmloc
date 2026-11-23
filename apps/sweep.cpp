// Monte Carlo sweeps. Every number in the README comes from the CSV files this
// program writes.
//
//   sweep [--quick] [--out DIR] [--only NAME] [--threads N]
//
// Experiments (NAME): estimation, calibration, detection, spoof_rate,
// attack_magnitude, collision.
// --quick runs a tenth of the seeds (used by CI and compared with results/quick).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "swarmloc/experiment.hpp"

using namespace swarmloc;

namespace {

struct Options {
  bool quick = false;
  std::string out = "results";
  std::string only;
  int threads = 0;
};

// Seeds used to choose detector thresholds are disjoint from the seeds every
// reported number is measured on.
const std::uint64_t kEvalSeed = 1;
const std::uint64_t kCalibrationSeed = 100001;

int scaled(const Options& opt, int runs) { return opt.quick ? std::max(30, runs / 10) : runs; }

std::string fmt(double v, int digits = 4) {
  if (std::isnan(v)) return "nan";
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", digits, v);
  return buf;
}

Config base_config() {
  Config cfg;
  // The swarm always flies with ORCA on estimated positions unless an
  // experiment says otherwise: without avoidance the drones pass through each
  // other, which is not a condition any filter would be used in.
  cfg.avoidance = Avoidance::Orca;
  cfg.avoid_source = PosSource::Estimated;
  return cfg;
}

// ---------------------------------------------------------------- estimation
void run_estimation(const Options& opt) {
  const int runs = scaled(opt, 500);
  struct Condition {
    const char* name;
    int outage_count;
  };
  const Condition conditions[] = {{"nominal", 0}, {"outage_3_of_6", 3}, {"outage_all", 6}};
  const FilterMode filters[] = {FilterMode::Solo, FilterMode::Naive, FilterMode::CI};

  std::ofstream summary(opt.out + "/estimation_summary.csv");
  summary << "condition,filter,runs,rmse_all_m,rmse_outage_m,nees_mean,nees_frac_in,"
             "nees_frac_above,nees_frac_below,pos_nees_mean,pos_nees_frac_in,pos_nees_frac_above,"
             "gps_nis_mean,gps_nis_frac_in,gps_nis_frac_above,range_nis_mean,range_nis_frac_in,"
             "range_nis_frac_above,range_nis_frac_below,range_updates_per_run,"
             "gps_valid_rejected_frac,gps_outlier_rejected_frac,gps_resets_per_run\n";
  std::ofstream series(opt.out + "/estimation_timeseries.csv");
  series << "condition,filter,t,err_mean,err_p05,err_p50,err_p95,sigma_mean,nees_drone0_mean,"
            "nees_lo,nees_hi\n";

  for (const Condition& cond : conditions) {
    for (FilterMode filter : filters) {
      Config cfg = base_config();
      cfg.filter = filter;
      cfg.record_series = true;
      for (int d = 0; d < cond.outage_count; ++d) cfg.outage_drones.push_back(d);
      const auto results = run_many(cfg, kEvalSeed, runs, opt.threads);
      const int n = cfg.n_drones;

      double sq = 0, sq_out = 0;
      long cnt = 0, cnt_out = 0, valid = 0, valid_rej = 0, outl = 0, outl_rej = 0, resets = 0;
      for (const RunResult& r : results) {
        sq += r.sq_err_sum;
        cnt += r.err_count;
        sq_out += r.sq_err_outage_sum;
        cnt_out += r.err_outage_count;
        valid += r.gps_valid;
        valid_rej += r.gps_valid_rejected;
        outl += r.gps_outliers;
        outl_rej += r.gps_outliers_rejected;
        resets += r.gps_resets;
      }
      using Series = const std::vector<float>&;
      const Consistency nees =
          consistency(results, [](const RunResult& r) -> Series { return r.nees9; }, 9);
      const Consistency pnees =
          consistency(results, [](const RunResult& r) -> Series { return r.nees3; }, 3);
      const Consistency gnis =
          consistency(results, [](const RunResult& r) -> Series { return r.gps_nis; }, 3);
      const Consistency rnis =
          consistency(results, [](const RunResult& r) -> Series { return r.range_nis; }, 1);

      summary << cond.name << ',' << to_string(filter) << ',' << runs << ','
              << fmt(std::sqrt(sq / cnt)) << ','
              << fmt(cnt_out ? std::sqrt(sq_out / cnt_out) : std::nan("")) << ','
              << fmt(nees.mean, 3) << ',' << fmt(nees.frac_in) << ',' << fmt(nees.frac_above) << ','
              << fmt(nees.frac_below) << ',' << fmt(pnees.mean, 3) << ',' << fmt(pnees.frac_in)
              << ',' << fmt(pnees.frac_above) << ',' << fmt(gnis.mean, 3) << ','
              << fmt(gnis.frac_in) << ',' << fmt(gnis.frac_above) << ','
              << fmt(rnis.samples ? rnis.mean : std::nan(""), 3) << ','
              << fmt(rnis.cells ? rnis.frac_in : std::nan("")) << ','
              << fmt(rnis.cells ? rnis.frac_above : std::nan("")) << ','
              << fmt(rnis.cells ? rnis.frac_below : std::nan("")) << ','
              << fmt(static_cast<double>(rnis.samples) / runs, 1) << ','
              << fmt(static_cast<double>(valid_rej) / std::max(1L, valid), 5) << ','
              << fmt(static_cast<double>(outl_rej) / std::max(1L, outl)) << ','
              << fmt(static_cast<double>(resets) / runs, 3) << '\n';

      // Time series over the drones that lose GPS (all drones in the nominal case).
      const int focus = cond.outage_count > 0 ? cond.outage_count : n;
      const int n_log = results.front().n_log;
      const Interval bounds = chi2_mean_bounds(runs, 9);
      std::vector<double> errs;
      for (int e = 0; e < n_log; ++e) {
        errs.clear();
        double sigma = 0, nees0 = 0;
        for (const RunResult& r : results) {
          for (int d = 0; d < focus; ++d) {
            errs.push_back(r.pos_err[e * n + d]);
            sigma += r.sigma_pos[e * n + d];
          }
          nees0 += r.nees9[e * n];
        }
        double mean = 0;
        for (double v : errs) mean += v;
        mean /= errs.size();
        const double p05 = quantile(errs, 0.05);
        const double p50 = quantile(errs, 0.50);
        const double p95 = quantile(errs, 0.95);
        series << cond.name << ',' << to_string(filter) << ',' << fmt(e * cfg.log_div * cfg.dt, 2)
               << ',' << fmt(mean) << ',' << fmt(p05) << ',' << fmt(p50) << ',' << fmt(p95) << ','
               << fmt(sigma / errs.size()) << ',' << fmt(nees0 / runs, 3) << ','
               << fmt(bounds.lo, 3) << ',' << fmt(bounds.hi, 3) << '\n';
      }
      std::printf("estimation %-14s %-5s rmse %.3f  nees %.2f (in %.3f)\n", cond.name,
                  to_string(filter), std::sqrt(sq / cnt), nees.mean, nees.frac_in);
      std::fflush(stdout);
    }
  }
}

// ----------------------------------------------------------------- detection
struct DetectionStats {
  int runs = 0;
  int detected = 0;              // attacker declared
  int honest_declared_runs = 0;  // runs in which at least one honest drone was declared
  double median_delay = std::nan(""), p90_delay = std::nan("");
  double honest_rmse = 0, honest_max_p95 = 0;
  double collisions_per_1000 = 0, near_misses_per_1000 = 0;
  double attacker_dev_median = 0;
  double track_rmse = std::nan("");
  std::vector<double> delays;
};

DetectionStats detection_stats(const std::vector<RunResult>& results, bool attack) {
  DetectionStats s;
  s.runs = static_cast<int>(results.size());
  double hsq = 0, tsq = 0;
  long hcnt = 0, tcnt = 0, coll = 0, near = 0;
  std::vector<double> max_errs, devs;
  for (const RunResult& r : results) {
    if (attack && r.attacker_declared) {
      ++s.detected;
      s.delays.push_back(r.attacker_declared_time - r.attack_start);
    }
    if (r.honest_declared > 0) ++s.honest_declared_runs;
    hsq += r.honest_sq_err_sum;
    hcnt += r.honest_err_count;
    tsq += r.track_sq_err_sum;
    tcnt += r.track_count;
    coll += r.collisions;
    near += r.near_misses;
    max_errs.push_back(r.honest_max_err);
    devs.push_back(r.attacker_dev_end);
  }
  std::vector<double> d = s.delays;
  if (!d.empty()) {
    s.median_delay = quantile(d, 0.5);
    s.p90_delay = quantile(d, 0.9);
  }
  s.honest_rmse = std::sqrt(hsq / std::max(1L, hcnt));
  s.honest_max_p95 = quantile(max_errs, 0.95);
  s.collisions_per_1000 = 1000.0 * coll / s.runs;
  s.near_misses_per_1000 = 1000.0 * near / s.runs;
  s.attacker_dev_median = quantile(devs, 0.5);
  if (tcnt > 0) s.track_rmse = std::sqrt(tsq / tcnt);
  return s;
}

void run_calibration(const Options& opt) {
  const int runs = scaled(opt, 300);
  std::ofstream out(opt.out + "/detector_calibration.csv");
  out << "detector,threshold,runs,false_alarm_runs,false_alarm_rate,false_alarm_lo,"
         "false_alarm_hi,spoof_detect_rate,spoof_median_delay_s,byz_detect_rate,"
         "byz_median_delay_s\n";
  struct Grid {
    const char* name;
    DetectorKind kind;
    double cusum_k;
    std::vector<double> thresholds;
  };
  const Grid grids[] = {
      {"cusum_k2", DetectorKind::Cusum, 2.0, {100, 150, 200, 300, 450, 700}},
      {"cusum_k4", DetectorKind::Cusum, 4.0, {40, 60, 80, 100, 150, 250}},
      {"chi2_single", DetectorKind::Chi2, 0.0, {6, 8, 10, 12, 16, 20}},
  };
  for (const Grid& grid : grids) {
    for (double thr : grid.thresholds) {
      Config cfg = base_config();
      cfg.detection = true;
      cfg.detector = grid.kind;
      cfg.cusum_k = grid.cusum_k;
      cfg.cusum_h = thr;
      cfg.chi2_thresh = thr;
      const DetectionStats clean =
          detection_stats(run_many(cfg, kCalibrationSeed, runs, opt.threads), false);
      cfg.attack = Attack::GpsSpoof;
      const DetectionStats spoof =
          detection_stats(run_many(cfg, kCalibrationSeed, runs, opt.threads), true);
      cfg.attack = Attack::Byzantine;
      const DetectionStats byz =
          detection_stats(run_many(cfg, kCalibrationSeed, runs, opt.threads), true);
      const Interval ci = wilson(clean.honest_declared_runs, runs);
      out << grid.name << ',' << fmt(thr, 1) << ',' << runs << ',' << clean.honest_declared_runs
          << ',' << fmt(static_cast<double>(clean.honest_declared_runs) / runs) << ',' << fmt(ci.lo)
          << ',' << fmt(ci.hi) << ',' << fmt(static_cast<double>(spoof.detected) / runs) << ','
          << fmt(spoof.median_delay, 2) << ',' << fmt(static_cast<double>(byz.detected) / runs)
          << ',' << fmt(byz.median_delay, 2) << '\n';
      std::printf(
          "calibration %-11s thr %6.1f  false alarms %d/%d  spoof delay %.2f  byz delay %.2f\n",
          grid.name, thr, clean.honest_declared_runs, runs, spoof.median_delay, byz.median_delay);
      std::fflush(stdout);
    }
  }
}

void run_detection(const Options& opt) {
  const int runs = scaled(opt, 1000);
  std::ofstream out(opt.out + "/detection_summary.csv");
  out << "attack,detection,detector,runs,detect_rate,detect_lo,detect_hi,median_delay_s,p90_delay_"
         "s,"
         "honest_declared_runs,honest_declared_rate,honest_declared_lo,honest_declared_hi,"
         "honest_rmse_m,honest_max_err_p95_m,collisions_per_1000,near_misses_per_1000,"
         "attacker_offcourse_median_m,track_rmse_m\n";
  std::ofstream times(opt.out + "/detection_times.csv");
  times << "attack,detector,seed,attack_start_s,delay_s\n";
  const Attack attacks[] = {Attack::None, Attack::GpsSpoof, Attack::Byzantine};
  // Detector settings fixed from detector_calibration.csv (calibration seeds):
  // the lowest threshold with no false declaration in 300 clean runs.
  struct Variant {
    bool detection;
    DetectorKind kind;
  };
  const Variant variants[] = {
      {false, DetectorKind::Cusum}, {true, DetectorKind::Cusum}, {true, DetectorKind::Chi2}};
  for (Attack attack : attacks) {
    for (const Variant& v : variants) {
      const bool detection = v.detection;
      Config cfg = base_config();
      cfg.attack = attack;
      cfg.detection = detection;
      cfg.detector = v.kind;
      const auto results = run_many(cfg, kEvalSeed, runs, opt.threads);
      const DetectionStats s = detection_stats(results, attack != Attack::None);
      const Interval det = wilson(s.detected, runs);
      const Interval fa = wilson(s.honest_declared_runs, runs);
      out << to_string(attack) << ',' << (detection ? "on" : "off") << ','
          << (detection ? to_string(v.kind) : "-") << ',' << runs << ','
          << fmt(static_cast<double>(s.detected) / runs) << ',' << fmt(det.lo) << ',' << fmt(det.hi)
          << ',' << fmt(s.median_delay, 2) << ',' << fmt(s.p90_delay, 2) << ','
          << s.honest_declared_runs << ','
          << fmt(static_cast<double>(s.honest_declared_runs) / runs) << ',' << fmt(fa.lo) << ','
          << fmt(fa.hi) << ',' << fmt(s.honest_rmse) << ',' << fmt(s.honest_max_p95, 3) << ','
          << fmt(s.collisions_per_1000, 1) << ',' << fmt(s.near_misses_per_1000, 1) << ','
          << fmt(s.attacker_dev_median, 3) << ',' << fmt(s.track_rmse, 3) << '\n';
      if (detection && attack != Attack::None) {
        for (std::size_t i = 0; i < results.size(); ++i) {
          const RunResult& r = results[i];
          times << to_string(attack) << ',' << to_string(v.kind) << ',' << kEvalSeed + i << ','
                << fmt(r.attack_start, 2) << ','
                << fmt(r.attacker_declared ? r.attacker_declared_time - r.attack_start
                                           : std::nan(""),
                       2)
                << '\n';
        }
      }
      std::printf(
          "detection %-9s det=%-3s detected %d/%d  median delay %.2f  honest rmse %.3f  "
          "collisions/1000 %.1f\n",
          to_string(attack), detection ? "on" : "off", s.detected, runs, s.median_delay,
          s.honest_rmse, s.collisions_per_1000);
      std::fflush(stdout);
    }
  }
}

void run_spoof_rate(const Options& opt) {
  const int runs = scaled(opt, 300);
  std::ofstream out(opt.out + "/spoof_rate_sweep.csv");
  out << "detector,spoof_rate_mps,runs,detect_rate,detect_lo,detect_hi,median_delay_s,p90_delay_s,"
         "median_offset_at_detection_m,honest_declared_runs\n";
  for (DetectorKind kind : {DetectorKind::Cusum, DetectorKind::Chi2}) {
    for (double rate : {0.05, 0.1, 0.2, 0.3, 0.5, 1.0, 2.0}) {
      Config cfg = base_config();
      cfg.attack = Attack::GpsSpoof;
      cfg.detection = true;
      cfg.detector = kind;
      cfg.spoof_rate = rate;
      const DetectionStats s = detection_stats(run_many(cfg, kEvalSeed, runs, opt.threads), true);
      const Interval det = wilson(s.detected, runs);
      out << to_string(kind) << ',' << fmt(rate, 2) << ',' << runs << ','
          << fmt(static_cast<double>(s.detected) / runs) << ',' << fmt(det.lo) << ',' << fmt(det.hi)
          << ',' << fmt(s.median_delay, 2) << ',' << fmt(s.p90_delay, 2) << ','
          << fmt(rate * s.median_delay, 2) << ',' << s.honest_declared_runs << '\n';
      std::printf("spoof_rate %-5s %.2f m/s  detected %d/%d  median delay %.2f s\n",
                  to_string(kind), rate, s.detected, runs, s.median_delay);
      std::fflush(stdout);
    }
  }
}

// ---------------------------------------------------------- attack magnitude
// Detection rate, delay and damage as a function of how big the lie is, for
// the three ways a drone can falsify its own broadcast. Each (attack, size) is
// run three times on the same seeds: detection off, CUSUM, single-sample.
void run_attack_magnitude(const Options& opt) {
  const int runs = scaled(opt, 500);
  std::ofstream out(opt.out + "/attack_magnitude.csv");
  out << "attack,magnitude,unit,detector,runs,detect_rate,detect_lo,detect_hi,median_delay_s,"
         "p90_delay_s,honest_declared_runs,honest_rmse_m,honest_rmse_no_detection_m,"
         "honest_max_err_p95_m,honest_max_err_p95_no_detection_m\n";
  struct Sweep {
    Attack attack;
    const char* unit;
    std::vector<double> sizes;
  };
  const Sweep sweeps[] = {
      {Attack::ByzBias, "m", {0.25, 0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0}},
      {Attack::Byzantine, "m/s", {0.05, 0.1, 0.2, 0.5, 1.0, 2.0}},
      {Attack::Replay, "s", {0.1, 0.2, 0.5, 1.0, 2.0, 4.0}},
  };
  for (const Sweep& sweep : sweeps) {
    for (double size : sweep.sizes) {
      Config cfg = base_config();
      cfg.attack = sweep.attack;
      cfg.byz_bias = size;
      cfg.byz_rate = size;
      cfg.replay_delay = size;
      cfg.detection = false;
      const DetectionStats off = detection_stats(run_many(cfg, kEvalSeed, runs, opt.threads), true);
      cfg.detection = true;
      for (DetectorKind kind : {DetectorKind::Cusum, DetectorKind::Chi2}) {
        cfg.detector = kind;
        const DetectionStats s = detection_stats(run_many(cfg, kEvalSeed, runs, opt.threads), true);
        const Interval det = wilson(s.detected, runs);
        out << to_string(sweep.attack) << ',' << fmt(size, 2) << ',' << sweep.unit << ','
            << to_string(kind) << ',' << runs << ',' << fmt(static_cast<double>(s.detected) / runs)
            << ',' << fmt(det.lo) << ',' << fmt(det.hi) << ',' << fmt(s.median_delay, 2) << ','
            << fmt(s.p90_delay, 2) << ',' << s.honest_declared_runs << ',' << fmt(s.honest_rmse)
            << ',' << fmt(off.honest_rmse) << ',' << fmt(s.honest_max_p95, 3) << ','
            << fmt(off.honest_max_p95, 3) << '\n';
        std::printf(
            "attack_magnitude %-9s %5.2f %-3s %-5s detected %d/%d  median delay %.2f s  "
            "honest rmse %.3f (no detection %.3f)\n",
            to_string(sweep.attack), size, sweep.unit, to_string(kind), s.detected, runs,
            s.median_delay, s.honest_rmse, off.honest_rmse);
        std::fflush(stdout);
      }
    }
  }
}

// ----------------------------------------------------------------- collision
void run_collision(const Options& opt) {
  const int runs = scaled(opt, 1000);
  std::ofstream out(opt.out + "/collision_summary.csv");
  out << "condition,avoidance,position_source,margin_sigma,runs,collisions_per_1000,"
         "collisions_se_per_1000,near_misses_per_1000,runs_with_collision,collision_run_rate,"
         "collision_run_lo,"
         "collision_run_hi,min_separation_p05_m,min_separation_median_m\n";
  struct Variant {
    Avoidance avoidance;
    PosSource source;
    double margin;
  };
  const Variant variants[] = {
      {Avoidance::None, PosSource::Estimated, 0.0},   {Avoidance::Simple, PosSource::Truth, 0.0},
      {Avoidance::Simple, PosSource::Estimated, 0.0}, {Avoidance::Orca, PosSource::Truth, 0.0},
      {Avoidance::Orca, PosSource::Estimated, 0.0},   {Avoidance::Orca, PosSource::Estimated, 2.0},
  };
  for (int outage : {0, 3}) {
    for (const Variant& v : variants) {
      Config cfg = base_config();
      cfg.avoidance = v.avoidance;
      cfg.avoid_source = v.source;
      cfg.margin_sigma = v.margin;
      for (int d = 0; d < outage; ++d) cfg.outage_drones.push_back(d);
      const auto results = run_many(cfg, kEvalSeed, runs, opt.threads);
      long coll = 0, near = 0, coll_runs = 0;
      double coll_sq = 0;
      std::vector<double> min_sep;
      for (const RunResult& r : results) {
        coll += r.collisions;
        coll_sq += static_cast<double>(r.collisions) * r.collisions;
        near += r.near_misses;
        if (r.collisions > 0) ++coll_runs;
        min_sep.push_back(r.min_separation);
      }
      const Interval ci = wilson(coll_runs, runs);
      // Standard error of the per-run collision count (collisions cluster in
      // a few bad runs, so this is wider than a Poisson error).
      const double coll_mean = static_cast<double>(coll) / runs;
      const double coll_var = std::max(0.0, coll_sq / runs - coll_mean * coll_mean);
      const double coll_se = std::sqrt(coll_var / runs);
      const double p05 = quantile(min_sep, 0.05);
      const double p50 = quantile(min_sep, 0.5);
      const char* cond = outage ? "outage_3_of_6" : "nominal";
      out << cond << ',' << to_string(v.avoidance) << ','
          << (v.avoidance == Avoidance::None ? "n/a" : to_string(v.source)) << ','
          << fmt(v.margin, 1) << ',' << runs << ',' << fmt(1000.0 * coll / runs, 1) << ','
          << fmt(1000.0 * coll_se, 1) << ',' << fmt(1000.0 * near / runs, 1) << ',' << coll_runs
          << ',' << fmt(static_cast<double>(coll_runs) / runs) << ',' << fmt(ci.lo) << ','
          << fmt(ci.hi) << ',' << fmt(p05, 3) << ',' << fmt(p50, 3) << '\n';
      std::printf("collision %-13s %-6s %-9s margin %.1f  collisions/1000 %.1f  near/1000 %.1f\n",
                  cond, to_string(v.avoidance), to_string(v.source), v.margin, 1000.0 * coll / runs,
                  1000.0 * near / runs);
      std::fflush(stdout);
    }
  }
}

void write_meta(const Options& opt) {
  const Config c = base_config();
  std::ofstream out(opt.out + "/meta.json");
  out << "{\n"
      << "  \"quick\": " << (opt.quick ? "true" : "false") << ",\n"
      << "  \"eval_first_seed\": " << kEvalSeed << ",\n"
      << "  \"calibration_first_seed\": " << kCalibrationSeed << ",\n"
      << "  \"n_drones\": " << c.n_drones << ",\n"
      << "  \"duration_s\": " << c.duration << ",\n"
      << "  \"imu_rate_hz\": " << 1.0 / c.dt << ",\n"
      << "  \"gps_rate_hz\": " << 1.0 / (c.dt * c.gps_div) << ",\n"
      << "  \"range_rate_hz\": " << 1.0 / (c.dt * c.range_div) << ",\n"
      << "  \"accel_noise_density\": " << c.accel_noise_density << ",\n"
      << "  \"bias_walk_density\": " << c.bias_walk_density << ",\n"
      << "  \"bias_init_sigma\": " << c.bias_init_sigma << ",\n"
      << "  \"gps_sigma_h_m\": " << c.gps_sigma_h << ",\n"
      << "  \"gps_sigma_v_m\": " << c.gps_sigma_v << ",\n"
      << "  \"gps_outlier_prob\": " << c.gps_outlier_prob << ",\n"
      << "  \"gps_dropout_prob\": " << c.gps_dropout_prob << ",\n"
      << "  \"range_sigma_m\": " << c.range_sigma << ",\n"
      << "  \"gate_prob\": " << c.gate_prob << ",\n"
      << "  \"collision_dist_m\": " << c.collision_dist << ",\n"
      << "  \"near_miss_dist_m\": " << c.near_miss_dist << ",\n"
      << "  \"protect_dist_m\": " << c.protect_dist << ",\n"
      << "  \"spoof_rate_mps\": " << c.spoof_rate << ",\n"
      << "  \"byz_rate_mps\": " << c.byz_rate << ",\n"
      << "  \"byz_max_m\": " << c.byz_max << ",\n"
      << "  \"byz_bias_m\": " << c.byz_bias << ",\n"
      << "  \"replay_delay_s\": " << c.replay_delay << ",\n"
      << "  \"cusum_k\": " << c.cusum_k << ",\n"
      << "  \"cusum_h\": " << c.cusum_h << ",\n"
      << "  \"chi2_thresh\": " << c.chi2_thresh << "\n"
      << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--quick") {
      opt.quick = true;
    } else if (arg == "--out" && i + 1 < argc) {
      opt.out = argv[++i];
    } else if (arg == "--only" && i + 1 < argc) {
      opt.only = argv[++i];
    } else if (arg == "--threads" && i + 1 < argc) {
      opt.threads = std::atoi(argv[++i]);
    } else {
      std::fprintf(stderr, "usage: sweep [--quick] [--out DIR] [--only NAME] [--threads N]\n");
      return 2;
    }
  }
  std::filesystem::create_directories(opt.out);
  auto wanted = [&](const char* name) { return opt.only.empty() || opt.only == name; };
  write_meta(opt);
  if (wanted("estimation")) run_estimation(opt);
  if (wanted("calibration")) run_calibration(opt);
  if (wanted("detection")) run_detection(opt);
  if (wanted("spoof_rate")) run_spoof_rate(opt);
  if (wanted("attack_magnitude")) run_attack_magnitude(opt);
  if (wanted("collision")) run_collision(opt);
  return 0;
}
