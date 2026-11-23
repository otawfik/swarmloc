#include "swarmloc/sim.hpp"

#include <algorithm>
#include <cmath>

#include "swarmloc/avoidance.hpp"
#include "swarmloc/chi2.hpp"

namespace swarmloc {

namespace {
const double kPi = 3.14159265358979323846;
const double kNaN = std::numeric_limits<double>::quiet_NaN();

Vec3 normal3(Rng& rng) {
  const double a = rng.normal();
  const double b = rng.normal();
  const double c = rng.normal();
  return {a, b, c};
}

Vec3 clamp_norm(const Vec3& v, double limit) {
  const double n = v.norm();
  return n > limit ? Vec3(v * (limit / n)) : v;
}

double max_eig(const Mat3& P) {
  return Eigen::SelfAdjointEigenSolver<Mat3>(P, Eigen::EigenvaluesOnly).eigenvalues()(2);
}
}  // namespace

Simulation::Simulation(const Config& cfg, std::uint64_t seed) : cfg_(cfg), rng_range_(seed, 1) {
  const int n = cfg_.n_drones;
  imu_noise_ = {cfg_.accel_noise_density, cfg_.bias_walk_density};
  n_steps_ = static_cast<int>(std::lround(cfg_.duration / cfg_.dt));
  gate3_ = chi2_quantile(cfg_.gate_prob, 3);
  gate1_ = chi2_quantile(cfg_.gate_prob, 1);

  // The compromised drone and the attack are drawn for every run, whether or
  // not an attack is enabled, so clean and attacked runs of one seed can be
  // compared over the same window and the same set of "honest" drones.
  Rng rng_attack(seed, 2);
  const int drawn = std::min(n - 1, static_cast<int>(rng_attack.uniform() * n));
  attacker_ = cfg_.attacker >= 0 ? cfg_.attacker : drawn;
  attack_start_ = rng_attack.uniform(cfg_.attack_start_min, cfg_.attack_start_max);
  const double heading = rng_attack.uniform(0.0, 2.0 * kPi);
  attack_dir_ = Vec3(std::cos(heading), std::sin(heading), 0.0);

  drones_.resize(n);
  for (int d = 0; d < n; ++d) {
    Drone& dr = drones_[d];
    dr.rng_imu = Rng(seed, 10 + d);
    dr.rng_gps = Rng(seed, 1000 + d);
    Rng rng_setup(seed, 2000 + d);

    // Planned path: across the circle and back.
    const double ang = 2.0 * kPi * d / n;
    const Vec3 radial(std::cos(ang), std::sin(ang), 0.0);
    auto jitter = [&]() {
      return Vec3(rng_setup.uniform(-1.0, 1.0) * cfg_.waypoint_jitter,
                  rng_setup.uniform(-1.0, 1.0) * cfg_.waypoint_jitter,
                  cfg_.altitude + rng_setup.uniform(-1.0, 1.0) * cfg_.alt_jitter);
    };
    dr.traj.a = cfg_.arena_radius * radial + jitter();
    dr.traj.b = -cfg_.arena_radius * radial + jitter();
    dr.traj.segment_time = cfg_.segment_time;
    dr.traj.delay = rng_setup.uniform(0.0, cfg_.start_delay_max);

    // One random GPS dropout window for some drones.
    const bool has_drop = rng_setup.uniform() < cfg_.gps_dropout_prob;
    const double len = rng_setup.uniform(cfg_.gps_dropout_min, cfg_.gps_dropout_max);
    const double start = rng_setup.uniform(5.0, std::max(5.0, cfg_.duration - len));
    if (has_drop) {
      dr.drop_start = start;
      dr.drop_end = start + len;
    }
    dr.forced_outage = std::find(cfg_.outage_drones.begin(), cfg_.outage_drones.end(), d) !=
                       cfg_.outage_drones.end();

    // Truth, and a filter initialised with an error drawn from its own P0.
    dr.p = dr.traj.a;
    dr.v = Vec3::Zero();
    dr.bias = cfg_.bias_init_sigma * normal3(rng_setup);
    dr.gust = cfg_.gust_sigma * normal3(rng_setup);
    dr.ekf.x.setZero();
    dr.ekf.x.segment<3>(0) = dr.p + cfg_.init_pos_sigma * normal3(rng_setup);
    dr.ekf.x.segment<3>(3) = dr.v + cfg_.init_vel_sigma * normal3(rng_setup);
    dr.ekf.P.setZero();
    dr.ekf.P.block<3, 3>(0, 0) = cfg_.init_pos_sigma * cfg_.init_pos_sigma * Mat3::Identity();
    dr.ekf.P.block<3, 3>(3, 3) = cfg_.init_vel_sigma * cfg_.init_vel_sigma * Mat3::Identity();
    dr.ekf.P.block<3, 3>(6, 6) = cfg_.bias_init_sigma * cfg_.bias_init_sigma * Mat3::Identity();
  }

  pairs_.resize(n * n);
  ranges_.assign(n * n, kNaN);
  tracks_.resize(n);
  if (cfg_.detection) {
    detector_ = std::make_unique<Detector>(n, cfg_.detector, cfg_.cusum_k, cfg_.cusum_h,
                                           cfg_.chi2_thresh, cfg_.votes_needed);
  }

  res_.n_drones = n;
  res_.attacker = attacker_;
  res_.attack_start = attack_start_;
  if (cfg_.record_series) {
    res_.n_log = (n_steps_ + cfg_.log_div - 1) / cfg_.log_div;
    res_.n_gps = (n_steps_ + cfg_.gps_div - 1) / cfg_.gps_div;
    res_.n_range = (n_steps_ + cfg_.range_div - 1) / cfg_.range_div;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    res_.pos_err.assign(res_.n_log * n, nan);
    res_.sigma_pos.assign(res_.n_log * n, nan);
    res_.nees9.assign(res_.n_log * n, nan);
    res_.nees3.assign(res_.n_log * n, nan);
    res_.gps_nis.assign(res_.n_gps * n, nan);
    res_.range_nis.assign(res_.n_range * n * n, nan);
  }
}

bool Simulation::gps_available(const Drone& d, double t) const {
  if (d.gps_disabled) return false;
  if (d.forced_outage && t >= cfg_.outage_start && t < cfg_.outage_end) return false;
  if (d.drop_start >= 0.0 && t >= d.drop_start && t < d.drop_end) return false;
  return true;
}

bool Simulation::distrusts(int i, int j) const {
  return detector_ && (detector_->declared(j) || detector_->accuses(i, j));
}

void Simulation::gps_epoch(double t) {
  const int n = cfg_.n_drones;
  const int epoch = k_ / cfg_.gps_div;
  const Vec3 sigma(cfg_.gps_sigma_h, cfg_.gps_sigma_h, cfg_.gps_sigma_v);
  for (int d = 0; d < n; ++d) {
    Drone& dr = drones_[d];
    // Every draw happens whether or not the fix is used, so the noise a drone
    // sees does not depend on which filter or scenario is being run.
    const Vec3 noise = sigma.cwiseProduct(normal3(dr.rng_gps));
    const bool outlier = dr.rng_gps.uniform() < cfg_.gps_outlier_prob;
    const Vec3 out_dir = normal3(dr.rng_gps).normalized();
    const double out_mag = dr.rng_gps.uniform(cfg_.gps_outlier_min, cfg_.gps_outlier_max);
    if (!gps_available(dr, t)) continue;

    Vec3 z = dr.p + noise;
    if (outlier) z += out_mag * out_dir;
    const bool spoofed = cfg_.attack == Attack::GpsSpoof && d == attacker_ && t >= attack_start_;
    if (spoofed) z += cfg_.spoof_rate * (t - attack_start_) * attack_dir_;

    UpdateInfo info = dr.ekf.update_position(z, sigma, gate3_);
    // Gate lockout recovery. If the filter has become confident in a wrong
    // position (for example it accepted an outlier as the first fix after an
    // outage, while its covariance was still wide), every correct fix after
    // that fails the gate and it never recovers. After `gps_reset_after`
    // consecutive rejections, re-initialise position from this fix and
    // re-inflate velocity, keeping the bias estimate.
    dr.gps_rejects = info.accepted ? 0 : dr.gps_rejects + 1;
    if (cfg_.gps_reset_after > 0 && dr.gps_rejects >= cfg_.gps_reset_after) {
      dr.ekf.x.segment<3>(0) = z;
      dr.ekf.P.block<3, 9>(0, 0).setZero();
      dr.ekf.P.block<9, 3>(0, 0).setZero();
      dr.ekf.P.block<3, 3>(0, 0) = sigma.cwiseProduct(sigma).asDiagonal();
      dr.ekf.P.block<3, 6>(3, 3).setZero();
      dr.ekf.P.block<6, 3>(3, 3).setZero();
      dr.ekf.P.block<3, 3>(3, 3) = 4.0 * Mat3::Identity();  // 2 m/s
      dr.gps_rejects = 0;
      ++res_.gps_resets;
      info.accepted = true;
    }
    if (outlier) {
      ++res_.gps_outliers;
      if (!info.accepted) ++res_.gps_outliers_rejected;
    } else {
      ++res_.gps_valid;
      if (!info.accepted) ++res_.gps_valid_rejected;
      if (cfg_.record_series && !spoofed) {
        res_.gps_nis[epoch * n + d] = static_cast<float>(info.nis);
      }
    }
  }
}

void Simulation::range_epoch(double t) {
  const int n = cfg_.n_drones;
  const int epoch = k_ / cfg_.range_div;
  const double range_var = cfg_.range_sigma * cfg_.range_sigma;
  const double epoch_dt = cfg_.range_div * cfg_.dt;

  // 1. Every drone broadcasts its position/velocity estimate and position
  //    covariance. All updates below use these snapshots, so the result does
  //    not depend on the order the drones are processed in.
  for (int d = 0; d < n; ++d) {
    Drone& dr = drones_[d];
    dr.bc_p = dr.ekf.pos();
    dr.bc_v = dr.ekf.vel();
    dr.bc_P = dr.ekf.pos_cov();
    dr.bc_t = t;
    if (d != attacker_) continue;
    if (cfg_.attack == Attack::Replay) {
      // Keep the attacker's honest broadcasts so old ones can be re-sent.
      replay_log_.push_back({dr.bc_p, dr.bc_v, dr.bc_P});
    }
    if (t < attack_start_) continue;
    if (cfg_.attack == Attack::Byzantine) {
      const double lie = std::min(cfg_.byz_max, cfg_.byz_rate * (t - attack_start_));
      dr.bc_p += lie * attack_dir_;  // false position, honest-looking covariance
    } else if (cfg_.attack == Attack::ByzBias) {
      dr.bc_p += cfg_.byz_bias * attack_dir_;
    } else if (cfg_.attack == Attack::Replay) {
      // A message that was true `replay_delay` seconds ago, sent as if fresh.
      const long back = std::lround(cfg_.replay_delay / epoch_dt);
      const long at = std::max(0L, static_cast<long>(replay_log_.size()) - 1 - back);
      const Broadcast& old = replay_log_[static_cast<std::size_t>(at)];
      dr.bc_p = old.p;
      dr.bc_v = old.v;
      dr.bc_P = old.P;
    }
  }

  // 2. Two-way ranging: one noisy range per pair, seen by both ends.
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      const double truth = (drones_[i].p - drones_[j].p).norm();
      const double meas = truth + cfg_.range_sigma * rng_range_.normal();
      const double r = truth <= cfg_.range_max ? meas : kNaN;
      ranges_[i * n + j] = r;
      ranges_[j * n + i] = r;
    }
  }

  // 3. Trust: compare each range with the distance implied by the reported
  //    position. Own position comes from the drone's own filter.
  if (detector_) {
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j < n; ++j) {
        const double r = ranges_[i * n + j];
        if (i == j || std::isnan(r)) continue;
        const Vec3 diff = drones_[i].ekf.pos() - drones_[j].bc_p;
        const double dist = diff.norm();
        if (dist < 1e-6) continue;
        const Vec3 u = diff / dist;
        const double S =
            u.dot(drones_[i].ekf.pos_cov() * u) + u.dot(drones_[j].bc_P * u) + range_var;
        detector_->observe(i, j, r - dist, S);
      }
    }
    for (int j : detector_->tally(t)) {
      ++res_.n_declared;
      if (j == attacker_ && cfg_.attack != Attack::None) {
        res_.attacker_declared = true;
        res_.attacker_declared_time = t;
      } else {
        ++res_.honest_declared;
      }
      // Start a range-only track of the declared drone from where it last
      // claimed to be. Horizontal claim may be far off; altitude is kept tight
      // because ranges from a near-coplanar swarm barely observe it.
      tracks_[j].init(drones_[j].bc_p, drones_[j].bc_v, Vec3(15.0, 15.0, 2.0), 3.0);
      const bool malicious = falsifies_broadcast(cfg_.attack) && j == attacker_;
      if (cfg_.self_recovery && !malicious) {
        // The drone accepts the verdict: its GPS is the odd one out. Stop
        // using it, admit a large position error, re-localise from ranges.
        Drone& dr = drones_[j];
        dr.gps_disabled = true;
        dr.ekf.P.block<3, 3>(0, 0) += 15.0 * 15.0 * Mat3::Identity();
        dr.ekf.P.block<3, 3>(3, 3) += 1.0 * Mat3::Identity();
        detector_->reset_view(j);
      }
    }
    // 4. Update the tracks of declared drones from trusted observers.
    for (int j = 0; j < n; ++j) {
      if (!tracks_[j].active) continue;
      tracks_[j].predict(epoch_dt, 3.0);
      for (int i = 0; i < n; ++i) {
        const double r = ranges_[i * n + j];
        if (i == j || std::isnan(r) || detector_->declared(i)) continue;
        tracks_[j].update_range(drones_[i].bc_p, drones_[i].bc_P, r, range_var);
      }
      if (j == attacker_) {
        res_.track_sq_err_sum += (tracks_[j].pos() - drones_[j].p).squaredNorm();
        ++res_.track_count;
      }
    }
  }

  // 5. Cooperative update of each drone's own filter.
  if (cfg_.filter == FilterMode::Solo) return;
  const RangeFusion fusion = cfg_.filter == FilterMode::CI ? RangeFusion::CI : RangeFusion::Naive;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      const double r = ranges_[i * n + j];
      if (i == j || std::isnan(r) || distrusts(i, j)) continue;
      const UpdateInfo info = drones_[i].ekf.update_range(drones_[j].bc_p, drones_[j].bc_P, r,
                                                          range_var, fusion, gate1_);
      if (cfg_.record_series && info.used) {
        res_.range_nis[(epoch * n + i) * n + j] = static_cast<float>(info.nis);
      }
    }
  }
}

void Simulation::log_epoch(double t) {
  const int n = cfg_.n_drones;
  const int epoch = k_ / cfg_.log_div;
  for (int d = 0; d < n; ++d) {
    const Drone& dr = drones_[d];
    const Vec3 e = dr.ekf.pos() - dr.p;
    const double sq = e.squaredNorm();
    res_.sq_err_sum += sq;
    ++res_.err_count;
    if (dr.forced_outage && t >= cfg_.outage_start && t < cfg_.outage_end) {
      res_.sq_err_outage_sum += sq;
      ++res_.err_outage_count;
    }
    if (d != attacker_ && t >= attack_start_) {
      res_.honest_sq_err_sum += sq;
      ++res_.honest_err_count;
      res_.honest_max_err = std::max(res_.honest_max_err, std::sqrt(sq));
    }
    if (cfg_.record_series) {
      Vec9 err;
      err << e, dr.ekf.vel() - dr.v, dr.ekf.bias() - dr.bias;
      const int at = epoch * n + d;
      res_.pos_err[at] = static_cast<float>(std::sqrt(sq));
      res_.sigma_pos[at] = static_cast<float>(std::sqrt(dr.ekf.pos_cov().trace()));
      res_.nees9[at] = static_cast<float>(err.dot(dr.ekf.P.ldlt().solve(err)));
      res_.nees3[at] = static_cast<float>(e.dot(dr.ekf.pos_cov().ldlt().solve(e)));
    }
  }
}

void Simulation::control_epoch(double t) {
  const int n = cfg_.n_drones;
  AvoidParams params;
  params.protect_dist = cfg_.protect_dist;
  params.horizon = cfg_.avoid_horizon;
  params.v_max = cfg_.v_max;
  params.step = cfg_.control_div * cfg_.dt;
  params.climb_rate = cfg_.simple_climb;
  const bool truth = cfg_.avoid_source == PosSource::Truth;

  std::vector<Neighbor> neighbors;
  for (int i = 0; i < n; ++i) {
    Drone& me = drones_[i];
    const RefState ref = me.traj.at(t);
    const Vec3 v_pref = clamp_norm(ref.v + cfg_.kp * (ref.p - me.ekf.pos()), cfg_.v_max);
    if (cfg_.avoidance == Avoidance::None) {
      me.v_cmd = v_pref;
      continue;
    }
    const Vec3 my_p = truth ? me.p : me.ekf.pos();
    const Vec3 my_v = truth ? me.v : me.ekf.vel();
    const double my_var = max_eig(me.ekf.pos_cov());

    neighbors.clear();
    for (int j = 0; j < n; ++j) {
      if (j == i) continue;
      const Drone& other = drones_[j];
      Neighbor nb;
      nb.id = j;
      double other_var = 0.0;
      if (truth) {
        nb.p = other.p;
        nb.v = other.v;
      } else if (detector_ && detector_->declared(j) && tracks_[j].active) {
        // Its broadcasts are not believed: use the range-only track and do
        // all of the avoiding ourselves.
        nb.p = tracks_[j].pos();
        nb.v = tracks_[j].vel();
        nb.responsibility = 1.0;
        other_var = max_eig(tracks_[j].P.block<3, 3>(0, 0));
      } else {
        nb.p = other.bc_p + other.bc_v * (t - other.bc_t);
        nb.v = other.bc_v;
        other_var = max_eig(other.bc_P);
      }
      if (!truth && cfg_.margin_sigma > 0.0) {
        nb.extra_dist = cfg_.margin_sigma * std::sqrt(my_var + other_var);
      }
      if ((nb.p - my_p).norm() <= cfg_.sense_range) neighbors.push_back(nb);
    }
    if (cfg_.avoidance == Avoidance::Simple) {
      me.v_cmd = simple_rule_velocity(i, my_p, my_v, v_pref, neighbors, params);
    } else {
      me.v_cmd = orca_velocity(my_p, my_v, v_pref, neighbors, params);
    }
  }
}

void Simulation::dynamics() {
  const double dt = cfg_.dt;
  const double accel_sigma = cfg_.accel_noise_density / std::sqrt(dt);
  const double bias_step = cfg_.bias_walk_density * std::sqrt(dt);
  const double gust_step = cfg_.gust_sigma * std::sqrt(2.0 * dt / cfg_.gust_tau);
  for (Drone& dr : drones_) {
    // Velocity loop on the drone's own velocity estimate.
    const Vec3 a_cmd = clamp_norm(cfg_.kv * (dr.v_cmd - dr.ekf.vel()), cfg_.a_max);
    dr.gust += -dr.gust * (dt / cfg_.gust_tau) + gust_step * normal3(dr.rng_imu);
    const Vec3 a_true = a_cmd + dr.gust;
    dr.p += dr.v * dt + 0.5 * a_true * dt * dt;
    dr.v += a_true * dt;
    // Accelerometer: true acceleration + bias + white noise. The filter never
    // sees a_cmd or the gust directly.
    const Vec3 imu = a_true + dr.bias + accel_sigma * normal3(dr.rng_imu);
    dr.ekf.predict(imu, dt, imu_noise_);
    dr.bias += bias_step * normal3(dr.rng_imu);
  }
}

void Simulation::close_encounter(PairState& ps) {
  if (!ps.in_encounter) return;
  if (ps.min_d < cfg_.collision_dist) {
    ++res_.collisions;
  } else if (ps.min_d < cfg_.near_miss_dist) {
    ++res_.near_misses;
  }
  ps.in_encounter = false;
}

void Simulation::separation_check() {
  const int n = cfg_.n_drones;
  // An encounter starts when a pair comes inside the near-miss distance and
  // ends when it opens to 1.5x that. Each encounter counts once, as a
  // collision or as a near miss, by its minimum separation.
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      const double d = (drones_[i].p - drones_[j].p).norm();
      res_.min_separation = std::min(res_.min_separation, d);
      PairState& ps = pairs_[i * n + j];
      if (!ps.in_encounter) {
        if (d < cfg_.near_miss_dist) {
          ps.in_encounter = true;
          ps.min_d = d;
        }
      } else {
        ps.min_d = std::min(ps.min_d, d);
        if (d > 1.5 * cfg_.near_miss_dist) close_encounter(ps);
      }
    }
  }
}

void Simulation::step() {
  const double t = time();
  if (k_ % cfg_.gps_div == 0) gps_epoch(t);
  if (k_ % cfg_.range_div == 0) range_epoch(t);
  if (k_ % cfg_.log_div == 0) log_epoch(t);
  if (k_ % cfg_.control_div == 0) control_epoch(t);
  dynamics();
  separation_check();
  ++k_;
}

RunResult Simulation::finish() {
  for (PairState& ps : pairs_) close_encounter(ps);
  const Drone& att = drones_[attacker_];
  res_.attacker_dev_end = (att.p - att.traj.at(time()).p).norm();
  return res_;
}

RunResult run_once(const Config& cfg, std::uint64_t seed) {
  Simulation sim(cfg, seed);
  while (!sim.done()) sim.step();
  return sim.finish();
}

}  // namespace swarmloc
