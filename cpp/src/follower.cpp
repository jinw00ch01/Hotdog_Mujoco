#include "hotdog/follower.hpp"

#include <algorithm>
#include <cmath>

namespace hotdog {

void PathFollower::set_path(std::vector<Vec2> path, const FollowParams& params) {
  path_ = std::move(path);
  p_ = params;
  s_.assign(path_.size(), 0.0);
  for (std::size_t i = 1; i < path_.size(); ++i) s_[i] = s_[i - 1] + dist(path_[i - 1], path_[i]);
  index_ = 0;
  along_ = 0.0;
  cross_ = 0.0;
  done_ = path_.empty();
}

void PathFollower::clear() {
  path_.clear();
  s_.clear();
  done_ = true;
}

double PathFollower::remaining(Vec2 pos) const {
  if (path_.empty()) return 0.0;
  if (p_.waypoints) {
    if (index_ >= static_cast<int>(path_.size())) return 0.0;
    return dist(pos, path_[index_]) + (s_.back() - s_[index_]);
  }
  return std::max(0.0, s_.back() - along_);
}

Command PathFollower::update(Vec2 pos, double yaw) {
  if (done_ || path_.empty()) return {};
  return p_.waypoints ? update_waypoints(pos, yaw) : update_pursuit(pos, yaw);
}

Command PathFollower::update_waypoints(Vec2 pos, double yaw) {
  const int n = static_cast<int>(path_.size());
  while (index_ < n && dist(path_[index_], pos) < p_.reach) ++index_;
  if (index_ >= n) {
    done_ = true;
    return {};
  }
  const Vec2 d = path_[index_] - pos;
  const double err = wrap(std::atan2(d.y, d.x) - yaw);
  Command cmd;
  cmd.wz = clamp(p_.yaw_gain * err, -p_.max_wz, p_.max_wz);
  cmd.vx = std::fabs(err) > 0.5 ? 0.0 : p_.speed * std::cos(err);
  return cmd;
}

Command PathFollower::update_pursuit(Vec2 pos, double yaw) {
  const int n = static_cast<int>(path_.size());
  const Vec2 goal = path_.back();
  if (dist(pos, goal) < p_.reach && s_.back() - along_ < 2.0 * p_.reach + p_.lookahead) {
    done_ = true;
    return {};
  }
  // 길 위에서 가장 가까운 곳: 지금 있던 곳에서 앞으로만, 조금만 찾는다 (길이 겹쳐도 건너뛰지 않게).
  double best_d = 1e9, best_s = along_;
  for (int i = 0; i + 1 < n; ++i) {
    if (s_[i + 1] < along_ - 1e-9) continue;
    if (s_[i] > along_ + 1.5) break;
    const Vec2 a = path_[i], b = path_[i + 1];
    const Vec2 ab = b - a;
    const double len2 = ab.x * ab.x + ab.y * ab.y;
    double t = len2 > 1e-12 ? ((pos.x - a.x) * ab.x + (pos.y - a.y) * ab.y) / len2 : 0.0;
    t = clamp(t, 0.0, 1.0);
    const double s = s_[i] + t * std::sqrt(len2);
    if (s < along_) continue;
    const double d = dist(pos, a + ab * t);
    if (d < best_d - 1e-9) {
      best_d = d;
      best_s = s;
    }
  }
  if (n == 1) best_d = dist(pos, goal);
  along_ = best_s;
  cross_ = best_d;
  // 바라볼 점
  const double target_s = std::min(along_ + p_.lookahead, s_.back());
  Vec2 target = goal;
  for (int i = 0; i + 1 < n; ++i) {
    if (s_[i + 1] >= target_s) {
      const double seg = s_[i + 1] - s_[i];
      const double t = seg > 1e-9 ? (target_s - s_[i]) / seg : 0.0;
      target = path_[i] + (path_[i + 1] - path_[i]) * t;
      break;
    }
  }
  const Vec2 d = target - pos;
  const double range = norm(d);
  Command cmd;
  if (range < 1e-3) return cmd;
  const double err = wrap(std::atan2(d.y, d.x) - yaw);
  cmd.wz = clamp(p_.yaw_gain * err, -p_.max_wz, p_.max_wz);
  if (std::fabs(err) > p_.turn_in_place) return cmd;         // 먼저 돈다
  // 끝에 가까워지면 속도를 줄인다
  const double left = dist(pos, goal);
  const double slow = clamp(left / 0.6, 0.35, 1.0);
  cmd.vx = p_.speed * std::cos(err) * slow;
  // 바라보는 방향의 옆 성분만큼 옆걸음 (좁은 문을 지날 때 길 가운데로 붙는다)
  cmd.vy = clamp(p_.lateral_gain * range * std::sin(err), -p_.max_vy, p_.max_vy) * slow;
  return cmd;
}

}  // namespace hotdog
