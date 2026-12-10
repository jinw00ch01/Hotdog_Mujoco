// 격자 위의 경로 탐색.
//
// 8방향 격자에서 벽에 가까운 칸일수록 비용을 더 매겨, 길이 복도와 문 가운데를 지나게 한다.
// plan() 은 목표가 하나인 A*, flood() 는 한 점에서 모든 칸까지의 비용 (Dijkstra) 이다.
#pragma once

#include <cstdint>
#include <vector>

#include "hotdog/grid_map.hpp"

namespace hotdog {

struct PlanParams {
  double radius = 0.30;        // 로봇 반지름: 막힌 칸에서 이만큼은 떨어져야 지나간다 (m)
  double comfort = 0.70;       // 이보다 가까우면 비용을 더한다 (m)
  double weight = 4.0;         // 반지름까지 붙었을 때 더해지는 비용 배수
  double start_snap = 0.8;     // 출발 칸이 막혀 있으면 이 거리 안의 가장 가까운 빈 칸에서 출발한다 (m)
  double goal_snap = 1.2;      // 목표 칸에 못 가면 이 거리 안에서 갈 수 있는 가장 가까운 칸으로 간다 (m)
};

// 한 점에서 퍼뜨린 비용 지도.
struct Flood {
  int start = -1;                       // 출발 칸 (없으면 -1)
  std::vector<float> cost;              // 칸까지의 비용 (m 단위에 가까움). 못 가는 칸은 무한대
  std::vector<std::int32_t> parent;
  bool reached(int idx) const;
};

HOTDOG_API Flood flood(const GridMap& map, Vec2 start, const PlanParams& params);

// flood 결과에서 goal 까지의 길을 뽑는다. 못 가면 false. cost 는 길의 비용, snapped 는 실제로 닿는 점.
HOTDOG_API bool trace(const GridMap& map, const Flood& f, Vec2 goal, const PlanParams& params,
                      std::vector<Vec2>& path, double* cost = nullptr, Vec2* snapped = nullptr);

// start 에서 goal 까지의 길 (A*). 꺾이는 점만 남긴 선분들로 돌려준다.
HOTDOG_API bool plan(const GridMap& map, Vec2 start, Vec2 goal, const PlanParams& params,
                     std::vector<Vec2>& path, double* cost = nullptr);

HOTDOG_API double path_length(const std::vector<Vec2>& path);

// start 에서 출발해 points 를 모두 들르고 end 가까이에서 끝나는 방문 순서 (가까운 곳부터 + 2-opt).
// 갈 수 없는 점은 unreachable 에 담고 순서에서 뺀다.
HOTDOG_API std::vector<int> visit_order(const GridMap& map, Vec2 start, Vec2 end, const std::vector<Vec2>& points,
                                        const PlanParams& params, std::vector<int>* unreachable = nullptr);

}  // namespace hotdog
