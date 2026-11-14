#include "swarmloc/experiment.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <map>
#include <thread>

#include "swarmloc/chi2.hpp"

namespace swarmloc {

std::vector<RunResult> run_many(const Config& cfg, std::uint64_t first_seed, int runs,
                                int threads) {
  if (threads <= 0) threads = std::max(1u, std::thread::hardware_concurrency());
  threads = std::min(threads, std::max(1, runs));
  std::vector<RunResult> out(runs);
  std::atomic<int> next{0};
  auto worker = [&]() {
    for (int i = next.fetch_add(1); i < runs; i = next.fetch_add(1)) {
      out[i] = run_once(cfg, first_seed + static_cast<std::uint64_t>(i));
    }
  };
  std::vector<std::thread> pool;
  for (int t = 1; t < threads; ++t) pool.emplace_back(worker);
  worker();
  for (auto& th : pool) th.join();
  return out;
}

Interval wilson(long k, long n) {
  if (n <= 0) return {0.0, 1.0};
  const double z = 1.959963984540054;
  const double p = static_cast<double>(k) / n;
  const double denom = 1.0 + z * z / n;
  const double centre = (p + z * z / (2.0 * n)) / denom;
  const double half = z * std::sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / denom;
  return {std::max(0.0, centre - half), std::min(1.0, centre + half)};
}

double quantile(std::vector<double>& values, double q) {
  if (values.empty()) return std::nan("");
  std::sort(values.begin(), values.end());
  const double pos = q * (values.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(pos);
  const std::size_t hi = std::min(values.size() - 1, lo + 1);
  return values[lo] + (pos - lo) * (values[hi] - values[lo]);
}

Interval chi2_mean_bounds(long count, int dof) {
  const double k = static_cast<double>(count) * dof;
  return {chi2_quantile(0.025, k) / count, chi2_quantile(0.975, k) / count};
}

Consistency consistency(const std::vector<RunResult>& runs,
                        const std::function<const std::vector<float>&(const RunResult&)>& series,
                        int dof, int min_count) {
  Consistency out;
  if (runs.empty()) return out;
  const std::size_t cells = series(runs.front()).size();
  std::vector<double> sum(cells, 0.0);
  std::vector<long> count(cells, 0);
  double total = 0.0;
  for (const RunResult& r : runs) {
    const std::vector<float>& s = series(r);
    for (std::size_t c = 0; c < cells; ++c) {
      if (std::isnan(s[c])) continue;
      sum[c] += s[c];
      ++count[c];
      total += s[c];
      ++out.samples;
    }
  }
  std::map<long, Interval> cache;
  long in = 0, above = 0, below = 0;
  for (std::size_t c = 0; c < cells; ++c) {
    if (count[c] < min_count) continue;
    auto it = cache.find(count[c]);
    if (it == cache.end()) it = cache.emplace(count[c], chi2_mean_bounds(count[c], dof)).first;
    const double mean = sum[c] / count[c];
    if (mean > it->second.hi) {
      ++above;
    } else if (mean < it->second.lo) {
      ++below;
    } else {
      ++in;
    }
    ++out.cells;
  }
  if (out.samples > 0) out.mean = total / out.samples;
  if (out.cells > 0) {
    out.frac_in = static_cast<double>(in) / out.cells;
    out.frac_above = static_cast<double>(above) / out.cells;
    out.frac_below = static_cast<double>(below) / out.cells;
  }
  return out;
}

}  // namespace swarmloc
