// 길을 따라가는 속도 명령.
//
// 두 가지 방식이 있다.
//   추종 (기본): 길 위에서 앞쪽 lookahead 만큼 떨어진 점을 바라보며 간다. 층 안을 다닐 때 쓴다.
//   점 따라가기: 점을 하나씩 차례로 밟는다. 점과 점을 잇는 선 위에서 lookahead 앞을 바라보고, 방향이 많이 틀어져
//               있으면 제자리에서 먼저 돈다. 옆걸음과 감속이 없다. 계단에서 쓴다.
#pragma once

#include <vector>

#include "hotdog/types.hpp"

namespace hotdog {

struct FollowParams {
  bool waypoints = false;      // true 면 점 따라가기
  double speed = 0.7;          // 걷는 속도 (m/s)
  double lookahead = 0.6;      // 바라보는 점까지의 길 위 거리 (m)
  double reach = 0.25;         // 이 거리 안에 들면 닿은 것으로 본다 (m)
  double yaw_gain = 2.0;
  double max_wz = 1.0;         // rad/s
  double turn_in_place = 0.7;  // 방향 오차가 이보다 크면 제자리에서 돈다 (rad)
  double lateral_gain = 0.8;   // 추종: 길에서 옆으로 벗어난 만큼 옆걸음으로 되돌린다
  double max_vy = 0.2;         // m/s
};

class HOTDOG_API PathFollower {
 public:
  void set_path(std::vector<Vec2> path, const FollowParams& params);
  void clear();
  bool active() const { return !path_.empty(); }
  bool done() const { return done_; }
  Command update(Vec2 pos, double yaw);

  const std::vector<Vec2>& path() const { return path_; }
  int index() const { return index_; }               // 점 따라가기: 다음에 밟을 점의 번호
  double remaining(Vec2 pos) const;                   // 끝까지 남은 길 (m)
  double cross_track() const { return cross_; }      // 마지막 update 때 길에서 벗어난 거리 (m)
  // pos 에서 길을 따라 horizon 만큼 가는 동안 점 q 에 가장 가까워지는 거리 (m). 길이 없으면 아주 큰 값.
  double clearance_ahead(Vec2 pos, Vec2 q, double horizon) const;

 private:
  Command update_waypoints(Vec2 pos, double yaw);
  Command update_pursuit(Vec2 pos, double yaw);

  std::vector<Vec2> path_;
  std::vector<double> s_;      // 각 점까지의 누적 길이
  FollowParams p_;
  int index_ = 0;
  double along_ = 0.0;         // 추종: 길 위에서 지금 있는 곳
  double cross_ = 0.0;
  Vec2 start_;                 // 점 따라가기: 길을 받고 처음 있던 자리 (첫 점까지의 선의 시작)
  bool have_start_ = false;
  bool done_ = true;
};

}  // namespace hotdog
