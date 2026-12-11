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
  have_start_ = false;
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

double PathFollower::clearance_ahead(Vec2 pos, Vec2 q, double horizon) const {
  if (done_ || path_.empty()) return 1e9;
  const int n = static_cast<int>(path_.size());
  // 지금 자리에서 시작해 앞으로 밟을 점들을 잇는 꺾은선
  int next = n;
  if (p_.waypoints) {
    next = index_;
  } else {
    for (int i = 0; i < n; ++i) {
      if (s_[i] > along_ + 1e-9) {
        next = i;
        break;
      }
    }
  }
  // 뒤에 있는 것은 세지 않는다: 첫 선분에서 q 가 출발점보다 뒤쪽이면 그 선분은 건너뛴다
  double best = 1e9, left = horizon;
  Vec2 a = pos;
  bool first = true;
  for (int i = next; i < n && left > 0.0; ++i) {
    const Vec2 ab = path_[i] - a;
    const double len = norm(ab);
    if (len > 1e-9) {
      const double use = std::min(len, left);
      const double t = ((q.x - a.x) * ab.x + (q.y - a.y) * ab.y) / (len * len);
      if (!first || t > 0.0) best = std::min(best, dist(q, a + ab * clamp(t, 0.0, use / len)));
      left -= use;
      first = false;
    }
    a = path_[i];
  }
  return best;
}

Command PathFollower::update(Vec2 pos, double yaw) {
  if (done_ || path_.empty()) return {};
  return p_.waypoints ? update_waypoints(pos, yaw) : update_pursuit(pos, yaw);
}

constexpr double kWaypointTurn = 0.35;   // 점 따라가기: 방향 오차가 이보다 크면 제자리에서 돈다 (rad)

Command PathFollower::update_waypoints(Vec2 pos, double yaw) {
  const int n = static_cast<int>(path_.size());
  if (!have_start_) {
    start_ = pos;
    have_start_ = true;
  }
  // 점에 닿았거나, 앞 점에서 그 점으로 가는 선을 따라 이미 지나쳤으면 다음 점으로 넘어간다
  auto passed = [&](int i) {
    if (dist(path_[i], pos) < p_.reach) return true;
    const Vec2 a = i > 0 ? path_[i - 1] : start_;
    const Vec2 seg = path_[i] - a;
    const double len = norm(seg);
    return len > 1e-6 && ((pos.x - a.x) * seg.x + (pos.y - a.y) * seg.y) / len >= len;
  };
  while (index_ < n && passed(index_)) ++index_;
  if (index_ >= n) {
    done_ = true;
    return {};
  }
  // 점을 곧장 바라보지 않고, 앞 점과 잇는 선 위에서 lookahead 앞을 바라본다. 모퉁이를 돌고 나서 선(계단 구간의
  // 가운데)으로 돌아오게 하려는 것이다. 점만 바라보면 계단참에서 돈 뒤 가운데 벽에 붙은 채로 계단에 들어선다.
  const Vec2 a = index_ > 0 ? path_[index_ - 1] : start_;
  const Vec2 seg = path_[index_] - a;
  const double len = norm(seg);
  Vec2 target = path_[index_];
  cross_ = 0.0;
  if (len > 1e-6) {
    const Vec2 u = seg * (1.0 / len);
    const double t = clamp((pos.x - a.x) * u.x + (pos.y - a.y) * u.y, 0.0, len);
    cross_ = (pos.x - a.x) * u.y - (pos.y - a.y) * u.x;
    target = a + u * std::min(len, t + p_.lookahead);
  }
  const Vec2 d = target - pos;
  const double err = wrap(std::atan2(d.y, d.x) - yaw);
  Command cmd;
  cmd.wz = clamp(p_.yaw_gain * err, -p_.max_wz, p_.max_wz);
  // 서 있거나 제 속도로 가거나 둘 중 하나다. 방향이 조금 틀어졌다고 속도를 줄이면 (speed * cos(err)) 느린 명령에서
  // 서 버리던 예전 보행 정책이 계단 첫 단에서 멈췄다 (README 의 "계단에서 굳던 버그").
  cmd.vx = std::fabs(err) > kWaypointTurn ? 0.0 : p_.speed;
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
