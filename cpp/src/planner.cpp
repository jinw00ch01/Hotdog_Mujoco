#include "hotdog/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace hotdog {

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();
const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

inline float cell_cost(const GridMap& map, int idx, const PlanParams& p) {
  const double c = map.clearance(idx);
  if (c >= p.comfort) return 1.0f;
  const double t = (p.comfort - c) / std::max(p.comfort - p.radius, 1e-6);
  return static_cast<float>(1.0 + p.weight * t * t);
}

// p 에서 max_dist 안에 있는, ok(idx) 를 만족하는 가장 가까운 칸. 없으면 -1.
template <typename Pred>
int nearest_cell(const GridMap& map, Vec2 p, double max_dist, Pred ok) {
  int cx, cy;
  map.to_cell(p, cx, cy);
  const int r = static_cast<int>(std::ceil(max_dist / map.res()));
  int best = -1;
  double best_d = max_dist;
  for (int iy = cy - r; iy <= cy + r; ++iy) {
    for (int ix = cx - r; ix <= cx + r; ++ix) {
      if (!map.inside(ix, iy)) continue;
      const int idx = map.index(ix, iy);
      const double d = dist(map.to_world(ix, iy), p);
      if (d <= best_d && ok(idx)) {
        best_d = d;
        best = idx;
      }
    }
  }
  return best;
}

struct Node {
  float f;
  int idx;
  bool operator>(const Node& o) const { return f > o.f; }
};

// goal_idx >= 0 이면 A* (목표에 닿으면 멈춘다), 아니면 전체로 퍼뜨린다.
Flood search(const GridMap& map, Vec2 start, const PlanParams& p, int goal_idx) {
  Flood out;
  out.cost.assign(map.size(), kInf);
  out.parent.assign(map.size(), -1);
  if (!map.valid()) return out;
  int sx, sy;
  int start_idx = -1;
  if (map.to_cell(start, sx, sy) && map.traversable(map.index(sx, sy), p.radius)) {
    start_idx = map.index(sx, sy);
  } else {
    start_idx = nearest_cell(map, start, p.start_snap, [&](int i) { return map.traversable(i, p.radius); });
  }
  if (start_idx < 0) return out;
  out.start = start_idx;
  const int nx = map.nx();
  const Vec2 goal = goal_idx >= 0 ? map.to_world(goal_idx) : Vec2{};
  auto heuristic = [&](int idx) -> float {
    if (goal_idx < 0) return 0.0f;
    return static_cast<float>(dist(map.to_world(idx), goal));
  };
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
  out.cost[start_idx] = 0.0f;
  open.push({heuristic(start_idx), start_idx});
  const float res = static_cast<float>(map.res());
  while (!open.empty()) {
    const Node cur = open.top();
    open.pop();
    const float g = out.cost[cur.idx];
    if (cur.f > g + heuristic(cur.idx) + 1e-4f) continue;      // 낡은 항목
    if (cur.idx == goal_idx) break;
    const int ix = cur.idx % nx, iy = cur.idx / nx;
    for (int k = 0; k < 8; ++k) {
      const int jx = ix + kDx[k], jy = iy + kDy[k];
      if (!map.inside(jx, jy)) continue;
      const int j = map.index(jx, jy);
      if (!map.traversable(j, p.radius)) continue;
      if (k >= 4) {                                             // 대각선: 모서리를 스치지 않게
        if (!map.traversable(map.index(jx, iy), p.radius) || !map.traversable(map.index(ix, jy), p.radius)) continue;
      }
      const float step = (k >= 4 ? 1.41421356f : 1.0f) * res;
      const float ng = g + step * 0.5f * (cell_cost(map, cur.idx, p) + cell_cost(map, j, p));
      if (ng < out.cost[j]) {
        out.cost[j] = ng;
        out.parent[j] = cur.idx;
        open.push({ng + heuristic(j), j});
      }
    }
  }
  return out;
}

// 목표 칸에 닿을 수 없을 때 대신 갈 칸. 가깝기만 한 칸이 아니라 둘레가 조금 트인 칸을 고른다.
// 벽이나 접근 금지 원에 바짝 붙은 칸에서는 제자리 돌기도, 거기서 문으로 나가기도 어렵다.
int goal_cell(const GridMap& map, const Flood& f, Vec2 goal, const PlanParams& p) {
  int gx, gy;
  if (map.to_cell(goal, gx, gy) && f.reached(map.index(gx, gy))) return map.index(gx, gy);
  map.to_cell(goal, gx, gy);
  const int r = static_cast<int>(std::ceil(p.goal_snap / map.res()));
  const double roomy = 0.5 * (p.radius + p.comfort);
  int best = -1;
  double best_score = 1e18;
  for (int iy = gy - r; iy <= gy + r; ++iy) {
    for (int ix = gx - r; ix <= gx + r; ++ix) {
      if (!map.inside(ix, iy)) continue;
      const int idx = map.index(ix, iy);
      const double d = dist(map.to_world(ix, iy), goal);
      if (d > p.goal_snap || !f.reached(idx)) continue;
      const double score = d + 3.0 * std::max(0.0, roomy - map.clearance(idx));
      if (score < best_score) {
        best_score = score;
        best = idx;
      }
    }
  }
  return best;
}

// 꺾이는 점만 남긴다: 건너뛴 선분이 원래 길의 양 끝보다 벽에 더 붙지 않을 때만 건너뛴다.
std::vector<Vec2> shortcut(const GridMap& map, const std::vector<Vec2>& pts, const PlanParams& p) {
  if (pts.size() <= 2) return pts;
  std::vector<Vec2> out{pts.front()};
  std::size_t i = 0;
  while (i + 1 < pts.size()) {
    std::size_t best = i + 1;
    const double ci = map.clearance(pts[i]);
    for (std::size_t j = pts.size() - 1; j > i + 1; --j) {
      const double need = std::min(p.comfort, std::min(ci, map.clearance(pts[j]))) - 0.5 * map.res();
      if (map.line_clear(pts[i], pts[j], std::max(need, p.radius))) {
        best = j;
        break;
      }
    }
    out.push_back(pts[best]);
    i = best;
  }
  return out;
}

}  // namespace

bool Flood::reached(int idx) const {
  return idx >= 0 && idx < static_cast<int>(cost.size()) && cost[idx] < kInf;
}

Flood flood(const GridMap& map, Vec2 start, const PlanParams& params) { return search(map, start, params, -1); }

bool trace(const GridMap& map, const Flood& f, Vec2 goal, const PlanParams& params, std::vector<Vec2>& path,
           double* cost, Vec2* snapped) {
  path.clear();
  if (f.start < 0) return false;
  const int g = goal_cell(map, f, goal, params);
  if (g < 0) return false;
  std::vector<Vec2> cells;
  for (int idx = g; idx >= 0; idx = f.parent[idx]) cells.push_back(map.to_world(idx));
  std::reverse(cells.begin(), cells.end());
  int gx, gy;
  const bool exact = map.to_cell(goal, gx, gy) && map.index(gx, gy) == g;
  if (exact) cells.back() = goal;                // 칸 가운데가 아니라 요청한 점에서 끝낸다
  path = shortcut(map, cells, params);
  if (cost != nullptr) *cost = f.cost[g];
  if (snapped != nullptr) *snapped = cells.back();
  return true;
}

bool plan(const GridMap& map, Vec2 start, Vec2 goal, const PlanParams& params, std::vector<Vec2>& path, double* cost) {
  path.clear();
  if (!map.valid()) return false;
  int gx, gy;
  int goal_idx = -1;
  if (map.to_cell(goal, gx, gy) && map.traversable(map.index(gx, gy), params.radius)) goal_idx = map.index(gx, gy);
  if (goal_idx >= 0) {
    const Flood f = search(map, start, params, goal_idx);
    if (f.reached(goal_idx)) {
      const bool ok = trace(map, f, goal, params, path, cost);
      if (ok && !path.empty()) path.front() = start;
      return ok;
    }
  }
  // 목표 칸이 막혔거나 닿지 않는다: 전체로 퍼뜨려 목표 가까이의 갈 수 있는 칸을 찾는다.
  const Flood f = search(map, start, params, -1);
  const bool ok = trace(map, f, goal, params, path, cost);
  if (ok && !path.empty()) path.front() = start;
  return ok;
}

double path_length(const std::vector<Vec2>& path) {
  double len = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) len += dist(path[i - 1], path[i]);
  return len;
}

std::vector<int> visit_order(const GridMap& map, Vec2 start, Vec2 end, const std::vector<Vec2>& points,
                             const PlanParams& params, std::vector<int>* unreachable) {
  const int n = static_cast<int>(points.size());
  if (unreachable != nullptr) unreachable->clear();
  // 비용 표: 0 = start, 1..n = points, n+1 = end
  std::vector<Vec2> nodes{start};
  nodes.insert(nodes.end(), points.begin(), points.end());
  nodes.push_back(end);
  const int m = n + 2;
  std::vector<double> c(static_cast<std::size_t>(m) * m, std::numeric_limits<double>::infinity());
  for (int a = 0; a < m - 1; ++a) {
    const Flood f = flood(map, nodes[a], params);
    for (int b = 0; b < m; ++b) {
      if (a == b) {
        c[a * m + b] = 0.0;
        continue;
      }
      const int g = goal_cell(map, f, nodes[b], params);
      if (g >= 0) c[a * m + b] = f.cost[g];
    }
  }
  auto cost = [&](int a, int b) { return std::min(c[a * m + b], c[b * m + a]); };

  std::vector<int> order;
  std::vector<bool> used(n, false);
  int cur = 0;
  for (int k = 0; k < n; ++k) {
    int best = -1;
    for (int j = 0; j < n; ++j) {
      if (used[j] || !std::isfinite(cost(0, j + 1))) continue;
      if (best < 0 || cost(cur, j + 1) < cost(cur, best + 1)) best = j;
    }
    if (best < 0) break;
    used[best] = true;
    order.push_back(best);
    cur = best + 1;
  }
  if (unreachable != nullptr) {
    for (int j = 0; j < n; ++j) {
      if (!used[j]) unreachable->push_back(j);
    }
  }
  // 2-opt: 출발점과 끝점은 고정하고 가운데 구간을 뒤집어 본다.
  const bool has_end = std::isfinite(cost(0, m - 1));
  auto tour = [&](const std::vector<int>& o) {
    double t = 0.0;
    int prev = 0;
    for (int j : o) {
      t += cost(prev, j + 1);
      prev = j + 1;
    }
    if (has_end) t += cost(prev, m - 1);
    return t;
  };
  bool improved = true;
  double best_len = tour(order);
  while (improved) {
    improved = false;
    for (std::size_t i = 0; i + 1 < order.size(); ++i) {
      for (std::size_t j = i + 1; j < order.size(); ++j) {
        std::vector<int> cand = order;
        std::reverse(cand.begin() + i, cand.begin() + j + 1);
        const double len = tour(cand);
        if (len + 1e-6 < best_len) {
          order.swap(cand);
          best_len = len;
          improved = true;
        }
      }
    }
  }
  return order;
}

}  // namespace hotdog
