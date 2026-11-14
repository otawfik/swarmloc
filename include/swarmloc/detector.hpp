#pragma once

#include <vector>

#include "swarmloc/config.hpp"

namespace swarmloc {

// Decides which drone is lying from range-vs-reported-position residuals.
//
// Drone i measures the range r_ij to drone j and compares it with the distance
// between its own estimate and the position j reports. With S the predicted
// variance of that difference, s = residual^2 / S is about chi-square(1) while
// both are honest. Each ordered pair (i, j) runs a one-sided CUSUM on s:
//     g <- max(0, g + s - k),   i accuses j when g >= h.
// A drone is declared compromised when a strict majority of the others accuse
// it. A lying drone disagrees with everyone, so it collects N-1 accusations;
// each honest drone collects at most one (from the liar).
class Detector {
 public:
  Detector(int n, DetectorKind kind, double k, double h, double chi2_thresh, int votes_needed);

  // Drone i's residual against drone j at this epoch.
  void observe(int i, int j, double residual, double S);
  // Count accusations; returns the drones newly declared at time t.
  std::vector<int> tally(double t);

  bool accuses(int i, int j) const { return accuse_[idx(i, j)]; }
  bool declared(int j) const { return declared_[j]; }
  double declared_time(int j) const { return declared_time_[j]; }
  int accusations(int j) const;
  // 1 = fully trusted, 0 = at the alarm threshold.
  double trust(int i, int j) const;
  double statistic(int i, int j) const { return g_[idx(i, j)]; }
  // Forget everything drone i holds against the others (used when i learns
  // that it is the one that is wrong).
  void reset_view(int i);
  int size() const { return n_; }

 private:
  int idx(int i, int j) const { return i * n_ + j; }
  int n_;
  DetectorKind kind_;
  double k_, h_, chi2_thresh_;
  int votes_needed_;
  std::vector<double> g_;
  std::vector<char> accuse_;
  std::vector<char> declared_;
  std::vector<double> declared_time_;
};

}  // namespace swarmloc
