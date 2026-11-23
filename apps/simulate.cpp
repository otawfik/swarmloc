// Run one configuration for one or more seeds and print a summary, or write a
// per-epoch trace of a single seed for the replay animation.
//
//   simulate [--seed N] [--runs M] [--trace out.csv] [--trace-every K] [key=value ...]
//
// --trace-every K writes every K-th step (default: every log epoch, 10 Hz).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "swarmloc/experiment.hpp"

using namespace swarmloc;

int main(int argc, char** argv) {
  Config cfg;
  std::uint64_t seed = 1;
  int runs = 1;
  std::string trace_path;
  int trace_every = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--seed" && i + 1 < argc) {
      seed = std::strtoull(argv[++i], nullptr, 10);
    } else if (arg == "--runs" && i + 1 < argc) {
      runs = std::atoi(argv[++i]);
    } else if (arg == "--trace" && i + 1 < argc) {
      trace_path = argv[++i];
    } else if (arg == "--trace-every" && i + 1 < argc) {
      trace_every = std::atoi(argv[++i]);
    } else if (!apply_override(cfg, arg)) {
      std::fprintf(stderr, "unknown argument: %s\n", arg.c_str());
      return 2;
    }
  }

  if (!trace_path.empty()) {
    std::ofstream out(trace_path);
    out << "t,drone,true_x,true_y,true_z,est_x,est_y,est_z,bc_x,bc_y,bc_z,sigma,ref_x,ref_y,"
           "is_attacker,attack_active,declared,accusations,min_trust,track_x,track_y,pxx,pxy,pyy\n";
    if (trace_every <= 0) trace_every = cfg.log_div;
    Simulation sim(cfg, seed);
    int k = 0;
    while (!sim.done()) {
      sim.step();
      if (k++ % trace_every != 0) continue;
      for (int d = 0; d < sim.n(); ++d) {
        const Vec3& p = sim.true_pos(d);
        const Vec3 e = sim.ekf(d).pos();
        const Vec3& b = sim.broadcast_pos(d);
        const RefState ref = sim.reference(d, sim.time());
        const Detector* det = sim.detector();
        double min_trust = 1.0;
        if (det) {
          for (int i = 0; i < sim.n(); ++i) {
            if (i != d) min_trust = std::min(min_trust, det->trust(i, d));
          }
        }
        // Median-ish view of how the others see drone d: lowest trust any holds.
        const bool tracked = sim.track(d).active;
        char line[512];
        std::snprintf(line, sizeof(line),
                      "%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,"
                      "%d,%d,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f\n",
                      sim.time(), d, p.x(), p.y(), p.z(), e.x(), e.y(), e.z(), b.x(), b.y(), b.z(),
                      std::sqrt(sim.ekf(d).pos_cov().trace()), ref.p.x(), ref.p.y(),
                      d == sim.attacker() && cfg.attack != Attack::None ? 1 : 0,
                      sim.attack_active() ? 1 : 0, det && det->declared(d) ? 1 : 0,
                      det ? det->accusations(d) : 0, min_trust,
                      tracked ? sim.track(d).pos().x() : std::nan(""),
                      tracked ? sim.track(d).pos().y() : std::nan(""), sim.ekf(d).P(0, 0),
                      sim.ekf(d).P(0, 1), sim.ekf(d).P(1, 1));
        out << line;
      }
    }
    const RunResult r = sim.finish();
    std::printf("trace written to %s (attacker %d, onset %.1f s, declared at %.1f s)\n",
                trace_path.c_str(), r.attacker, r.attack_start, r.attacker_declared_time);
    return 0;
  }

  cfg.record_series = true;
  const auto results = run_many(cfg, seed, runs);
  double sq = 0, sq_out = 0, hsq = 0;
  long cnt = 0, cnt_out = 0, hcnt = 0;
  int coll = 0, near = 0, detected = 0, honest_declared = 0;
  double delay = 0;
  for (const RunResult& r : results) {
    sq += r.sq_err_sum;
    cnt += r.err_count;
    sq_out += r.sq_err_outage_sum;
    cnt_out += r.err_outage_count;
    hsq += r.honest_sq_err_sum;
    hcnt += r.honest_err_count;
    coll += r.collisions;
    near += r.near_misses;
    honest_declared += r.honest_declared;
    if (r.attacker_declared) {
      ++detected;
      delay += r.attacker_declared_time - r.attack_start;
    }
  }
  const Consistency nees = consistency(
      results, [](const RunResult& r) -> const std::vector<float>& { return r.nees9; }, 9);
  const Consistency gnis = consistency(
      results, [](const RunResult& r) -> const std::vector<float>& { return r.gps_nis; }, 3);
  const Consistency rnis = consistency(
      results, [](const RunResult& r) -> const std::vector<float>& { return r.range_nis; }, 1);
  std::printf("runs %d  filter %s  attack %s  avoidance %s/%s\n", runs, to_string(cfg.filter),
              to_string(cfg.attack), to_string(cfg.avoidance), to_string(cfg.avoid_source));
  std::printf("pos RMSE %.3f m", std::sqrt(sq / cnt));
  if (cnt_out) std::printf("   outage-drone RMSE in window %.3f m", std::sqrt(sq_out / cnt_out));
  std::printf("   honest RMSE after onset %.3f m\n", std::sqrt(hsq / std::max(1L, hcnt)));
  std::printf("NEES(9) mean %.2f  in %.3f above %.3f below %.3f\n", nees.mean, nees.frac_in,
              nees.frac_above, nees.frac_below);
  std::printf("GPS NIS(3) mean %.2f in %.3f | range NIS(1) mean %.2f in %.3f above %.3f\n",
              gnis.mean, gnis.frac_in, rnis.mean, rnis.frac_in, rnis.frac_above);
  std::printf("collisions %d  near misses %d  (per %d runs)\n", coll, near, runs);
  std::printf("attacker declared in %d runs, mean delay %.2f s; honest drones declared: %d\n",
              detected, detected ? delay / detected : 0.0, honest_declared);
  return 0;
}
