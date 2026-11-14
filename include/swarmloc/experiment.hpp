#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "swarmloc/sim.hpp"

namespace swarmloc {

// Run seeds first_seed .. first_seed + runs - 1 on a thread pool. Results come
// back in seed order, so the output does not depend on the thread count.
std::vector<RunResult> run_many(const Config& cfg, std::uint64_t first_seed, int runs,
                                int threads = 0);

struct Interval {
  double lo, hi;
};
// Wilson 95% score interval for k successes in n trials.
Interval wilson(long k, long n);

// q-quantile (0..1) by linear interpolation; sorts its argument.
double quantile(std::vector<double>& values, double q);

// Monte Carlo chi-square consistency test. `series` picks a per-run vector of
// samples laid out as [cell]; a cell is one (epoch, drone) or (epoch, pair).
// For each cell the samples of all runs are averaged and compared with the
// two-sided 95% interval of chi2(count * dof) / count.
struct Consistency {
  double mean = 0.0;        // mean over every sample
  double frac_in = 0.0;     // fraction of cells whose average is inside the interval
  double frac_above = 0.0;  // above: filter is overconfident
  double frac_below = 0.0;  // below: filter is conservative
  long cells = 0;
  long samples = 0;
};
Consistency consistency(const std::vector<RunResult>& runs,
                        const std::function<const std::vector<float>&(const RunResult&)>& series,
                        int dof, int min_count = 30);

// 95% interval of the average of `count` chi-square(dof) samples.
Interval chi2_mean_bounds(long count, int dof);

}  // namespace swarmloc
