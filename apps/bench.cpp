// Throughput of the simulator itself.
//
//   bench [--out results/benchmark.csv] [--reps 5]
//
// Part 1, single thread: wall time of one 60 s run for N drones, for the bare
// per-drone filter and for the full stack (CI fusion, detector, ORCA). The
// arena radius grows with N so neighbour spacing on the circle stays the same.
// Part 2: Monte Carlo runs per second of the full 6-drone stack by thread count.
//
// Each configuration is repeated and both the fastest and the median wall time
// are written. The machine and compiler are recorded in the first comment line.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "swarmloc/experiment.hpp"

using namespace swarmloc;

namespace {

double seconds_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

struct Timing {
  double best = 0.0, median = 0.0;
};

template <typename F>
Timing time_it(int reps, F&& run) {
  std::vector<double> wall;
  for (int r = 0; r < reps; ++r) {
    const auto t0 = std::chrono::steady_clock::now();
    run(r);
    wall.push_back(seconds_since(t0));
  }
  std::sort(wall.begin(), wall.end());
  return {wall.front(), wall[wall.size() / 2]};
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_path = "results/benchmark.csv";
  std::string machine = "unspecified";
  int reps = 5;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--out" && i + 1 < argc) {
      out_path = argv[++i];
    } else if (arg == "--reps" && i + 1 < argc) {
      reps = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--machine" && i + 1 < argc) {
      machine = argv[++i];
    } else {
      std::fprintf(stderr, "usage: bench [--out FILE] [--reps N] [--machine NAME]\n");
      return 2;
    }
  }

  std::ofstream out(out_path);
  out << "# machine: " << machine << "; compiler: " << __VERSION__
      << "; hardware threads: " << std::thread::hardware_concurrency() << "; reps: " << reps
      << "\n";
  out << "part,n_drones,stack,threads,runs,sim_seconds,wall_s_best,wall_s_median,"
         "steps_per_s,drone_steps_per_s,realtime_factor,runs_per_s\n";

  struct Stack {
    const char* name;
    FilterMode filter;
    Avoidance avoidance;
    bool detection;
  };
  const Stack stacks[] = {
      {"ekf_only", FilterMode::Solo, Avoidance::None, false},
      {"ci_fusion", FilterMode::CI, Avoidance::None, false},
      {"full_stack", FilterMode::CI, Avoidance::Orca, true},
  };
  for (int n : {3, 6, 12, 24, 48}) {
    for (const Stack& st : stacks) {
      Config cfg;
      cfg.n_drones = n;
      cfg.arena_radius = std::max(30.0, 5.0 * n);
      cfg.filter = st.filter;
      cfg.avoidance = st.avoidance;
      cfg.detection = st.detection;
      const Timing t = time_it(reps, [&](int r) { run_once(cfg, 1 + r); });
      const double steps = cfg.duration / cfg.dt;
      char line[256];
      std::snprintf(line, sizeof(line), "single_run,%d,%s,1,1,%.0f,%.4f,%.4f,%.0f,%.0f,%.1f,\n", n,
                    st.name, cfg.duration, t.best, t.median, steps / t.best, steps * n / t.best,
                    cfg.duration / t.best);
      out << line;
      std::printf("N=%2d %-10s best %.4f s  %.0f steps/s  %.0fx real time\n", n, st.name, t.best,
                  steps / t.best, cfg.duration / t.best);
      std::fflush(stdout);
    }
  }

  const int runs = 96;
  for (int threads : {1, 2, 4, 6}) {
    Config cfg;
    cfg.filter = FilterMode::CI;
    cfg.avoidance = Avoidance::Orca;
    cfg.detection = true;
    const Timing t = time_it(std::min(reps, 3), [&](int) { run_many(cfg, 1, runs, threads); });
    char line[256];
    std::snprintf(line, sizeof(line), "monte_carlo,%d,full_stack,%d,%d,%.0f,%.4f,%.4f,,,,%.1f\n",
                  cfg.n_drones, threads, runs, cfg.duration, t.best, t.median, runs / t.best);
    out << line;
    std::printf("Monte Carlo, %d threads: %.1f runs/s\n", threads, runs / t.best);
    std::fflush(stdout);
  }
  return 0;
}
