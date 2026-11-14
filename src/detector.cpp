#include "swarmloc/detector.hpp"

#include <algorithm>

namespace swarmloc {

Detector::Detector(int n, DetectorKind kind, double k, double h, double chi2_thresh,
                   int votes_needed)
    : n_(n),
      kind_(kind),
      k_(k),
      h_(h),
      chi2_thresh_(chi2_thresh),
      votes_needed_(votes_needed > 0 ? votes_needed : (n - 1) / 2 + 1),
      g_(n * n, 0.0),
      accuse_(n * n, 0),
      declared_(n, 0),
      declared_time_(n, -1.0) {}

void Detector::observe(int i, int j, double residual, double S) {
  if (i == j || S <= 0.0) return;
  const double s = residual * residual / S;
  double& g = g_[idx(i, j)];
  if (kind_ == DetectorKind::Cusum) {
    g = std::max(0.0, g + s - k_);
    if (g >= h_) accuse_[idx(i, j)] = 1;
  } else {
    g = s;
    if (s >= chi2_thresh_) accuse_[idx(i, j)] = 1;
  }
}

int Detector::accusations(int j) const {
  int votes = 0;
  for (int i = 0; i < n_; ++i) {
    if (i != j && accuse_[idx(i, j)]) ++votes;
  }
  return votes;
}

std::vector<int> Detector::tally(double t) {
  std::vector<int> fresh;
  for (int j = 0; j < n_; ++j) {
    if (declared_[j]) continue;
    if (accusations(j) >= votes_needed_) {
      declared_[j] = 1;
      declared_time_[j] = t;
      fresh.push_back(j);
    }
  }
  return fresh;
}

double Detector::trust(int i, int j) const {
  if (accuse_[idx(i, j)]) return 0.0;
  const double limit = kind_ == DetectorKind::Cusum ? h_ : chi2_thresh_;
  return std::clamp(1.0 - g_[idx(i, j)] / limit, 0.0, 1.0);
}

void Detector::reset_view(int i) {
  for (int j = 0; j < n_; ++j) {
    g_[idx(i, j)] = 0.0;
    accuse_[idx(i, j)] = 0;
  }
}

}  // namespace swarmloc
