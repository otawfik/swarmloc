#include "swarmloc/avoidance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace swarmloc {

Cpa closest_approach(const Vec3& dp, const Vec3& dv, double horizon) {
  const double vv = dv.squaredNorm();
  double t = 0.0;
  if (vv > 1e-12) t = std::clamp(-dp.dot(dv) / vv, 0.0, horizon);
  return {t, (dp + dv * t).norm()};
}

Vec3 simple_rule_velocity(int self_id, const Vec3& p, const Vec3& v, const Vec3& v_pref,
                          const std::vector<Neighbor>& neighbors, const AvoidParams& params) {
  int advisory = 0;
  for (const Neighbor& nb : neighbors) {
    const Cpa cpa = closest_approach(nb.p - p, nb.v - v, params.horizon);
    if (cpa.dist >= params.protect_dist + nb.extra_dist) continue;
    const double dz = p.z() - nb.p.z();
    bool above = dz > 0.0;
    if (std::abs(dz) < 0.2) above = self_id < nb.id;  // too close to call: lower id goes up
    advisory += above ? 1 : -1;
  }
  Vec3 out = v_pref;
  out.z() += params.climb_rate * std::clamp(advisory, -1, 1);
  return out;
}

HalfSpace orca_half_space(const Vec3& p, const Vec3& v, const Neighbor& nb,
                          const AvoidParams& params) {
  const Vec3 rel_pos = nb.p - p;
  const Vec3 rel_vel = v - nb.v;
  const double dist_sq = rel_pos.squaredNorm();
  const double radius = params.protect_dist + nb.extra_dist;
  const double radius_sq = radius * radius;
  const double tau = params.horizon;

  Vec3 u;
  Vec3 normal;
  if (dist_sq > radius_sq) {
    // Not yet inside the protected distance. The velocity obstacle is a cone
    // with a spherical cap; find the nearest point on its boundary.
    const Vec3 w = rel_vel - rel_pos / tau;
    const double w_len_sq = w.squaredNorm();
    const double dot1 = w.dot(rel_pos);
    if (dot1 < 0.0 && dot1 * dot1 > radius_sq * w_len_sq) {
      const double w_len = std::sqrt(w_len_sq);
      normal = w / w_len;
      u = (radius / tau - w_len) * normal;
    } else {
      const double a = dist_sq;
      const double b = rel_pos.dot(rel_vel);
      const double c =
          rel_vel.squaredNorm() - rel_pos.cross(rel_vel).squaredNorm() / (dist_sq - radius_sq);
      const double t = (b + std::sqrt(std::max(0.0, b * b - a * c))) / a;
      const Vec3 ww = rel_vel - t * rel_pos;
      const double ww_len = ww.norm();
      if (ww_len < 1e-12) {
        normal = -rel_pos.normalized();
        u = Vec3::Zero();
      } else {
        normal = ww / ww_len;
        u = (radius * t - ww_len) * normal;
      }
    }
  } else {
    // Already too close: get out within one guidance step.
    const double inv_step = 1.0 / params.step;
    const Vec3 w = rel_vel - inv_step * rel_pos;
    const double w_len = w.norm();
    if (w_len < 1e-12) {
      normal = Vec3::UnitZ();
      u = radius * inv_step * normal;
    } else {
      normal = w / w_len;
      u = (radius * inv_step - w_len) * normal;
    }
  }
  return {v + nb.responsibility * u, normal};
}

namespace {

bool satisfies(const Vec3& v, const std::vector<HalfSpace>& planes, double slack) {
  for (const HalfSpace& h : planes) {
    if ((v - h.point).dot(h.normal) < -slack - 1e-9) return false;
  }
  return true;
}

// Closest point to v_pref with every plane shifted outward by `slack`.
// Returns false if no point satisfies all of them.
bool project(const Vec3& v_pref, const std::vector<HalfSpace>& planes, double slack, Vec3* out) {
  if (satisfies(v_pref, planes, slack)) {
    *out = v_pref;
    return true;
  }
  const int n = static_cast<int>(planes.size());
  double best = std::numeric_limits<double>::infinity();
  bool found = false;
  auto consider = [&](const Vec3& cand) {
    const double d = (cand - v_pref).squaredNorm();
    if (d < best && satisfies(cand, planes, slack)) {
      best = d;
      *out = cand;
      found = true;
    }
  };
  // Offset b_k such that plane k is n_k . v = b_k.
  auto offset = [&](int k) { return planes[k].normal.dot(planes[k].point) - slack; };

  for (int i = 0; i < n; ++i) {
    const Vec3& ni = planes[i].normal;
    consider(v_pref + (offset(i) - ni.dot(v_pref)) * ni);
    for (int j = i + 1; j < n; ++j) {
      const Vec3& nj = planes[j].normal;
      Eigen::Matrix2d G;
      G << 1.0, ni.dot(nj), ni.dot(nj), 1.0;
      if (std::abs(G.determinant()) > 1e-9) {
        const Eigen::Vector2d rhs(offset(i) - ni.dot(v_pref), offset(j) - nj.dot(v_pref));
        const Eigen::Vector2d lam = G.inverse() * rhs;
        consider(v_pref + lam(0) * ni + lam(1) * nj);
      }
      for (int k = j + 1; k < n; ++k) {
        const Vec3& nk = planes[k].normal;
        Mat3 A;
        A.row(0) = ni.transpose();
        A.row(1) = nj.transpose();
        A.row(2) = nk.transpose();
        if (std::abs(A.determinant()) > 1e-9) {
          consider(A.inverse() * Vec3(offset(i), offset(j), offset(k)));
        }
      }
    }
  }
  return found;
}

}  // namespace

Vec3 closest_in_half_spaces(const Vec3& v_pref, const std::vector<HalfSpace>& planes,
                            bool* feasible) {
  Vec3 out = v_pref;
  if (project(v_pref, planes, 0.0, &out)) {
    if (feasible) *feasible = true;
    return out;
  }
  if (feasible) *feasible = false;
  // Infeasible: relax every half-space by the same amount, as little as possible.
  double lo = 0.0;
  double hi = 1.0;
  while (!project(v_pref, planes, hi, &out) && hi < 1e6) hi *= 2.0;
  for (int i = 0; i < 30; ++i) {
    const double mid = 0.5 * (lo + hi);
    Vec3 cand;
    if (project(v_pref, planes, mid, &cand)) {
      hi = mid;
      out = cand;
    } else {
      lo = mid;
    }
  }
  return out;
}

Vec3 orca_velocity(const Vec3& p, const Vec3& v, const Vec3& v_pref,
                   const std::vector<Neighbor>& neighbors, const AvoidParams& params) {
  std::vector<HalfSpace> planes;
  planes.reserve(neighbors.size());
  for (const Neighbor& nb : neighbors) planes.push_back(orca_half_space(p, v, nb, params));
  Vec3 out = closest_in_half_spaces(v_pref, planes);
  const double speed = out.norm();
  if (speed > params.v_max) out *= params.v_max / speed;
  return out;
}

}  // namespace swarmloc
