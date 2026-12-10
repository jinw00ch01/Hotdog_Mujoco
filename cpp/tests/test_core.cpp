// hotdog_core 단위 시험. 시뮬레이터 없이, 평면 위를 미끄러지는 가짜 로봇으로 임무 상태기계까지 돌려 본다.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "hotdog/c_api.h"
#include "hotdog/follower.hpp"
#include "hotdog/grid_map.hpp"
#include "hotdog/mission.hpp"
#include "hotdog/planner.hpp"

using namespace hotdog;

static int g_failed = 0;

#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                 \
      ++g_failed;                                                                   \
    }                                                                               \
  } while (0)

// 글자 그림으로 지도를 만든다: '#' 벽(높음), 'o' 낮은 가구, 나머지는 빈 칸. 한 글자가 0.5 m, 격자는 0.1 m.
struct Ascii {
  int nx = 0, ny = 0;
  std::vector<std::uint8_t> occ, high;
  static constexpr double kRes = 0.1;
  static constexpr int kScale = 5;
  explicit Ascii(const std::vector<std::string>& rows) {
    ny = static_cast<int>(rows.size()) * kScale;
    nx = static_cast<int>(rows[0].size()) * kScale;
    occ.assign(static_cast<std::size_t>(nx) * ny, 0);
    high = occ;
    for (int r = 0; r < static_cast<int>(rows.size()); ++r) {
      for (int c = 0; c < static_cast<int>(rows[r].size()); ++c) {
        const char ch = rows[rows.size() - 1 - r][c];      // 그림의 아랫줄이 y = 0
        for (int dy = 0; dy < kScale; ++dy) {
          for (int dx = 0; dx < kScale; ++dx) {
            const int idx = (r * kScale + dy) * nx + c * kScale + dx;
            occ[idx] = (ch == '#' || ch == 'o') ? 1 : 0;
            high[idx] = ch == '#' ? 1 : 0;
          }
        }
      }
    }
  }
  GridMap map() const { return GridMap(nx, ny, kRes, 0.0, 0.0, occ.data(), high.data()); }
  static Vec2 at(double col, double row_from_bottom) { return {(col + 0.5) * 0.5, (row_from_bottom + 0.5) * 0.5}; }
};

// 방 둘(왼쪽, 오른쪽)이 문 하나로 이어진 층. 가로 12 m, 세로 6 m.
static const std::vector<std::string> kTwoRooms = {
    "########################",
    "#..........#...........#",
    "#..........#...........#",
    "#..........#...........#",
    "#..........#.....oo....#",
    "#......................#",
    "#......................#",
    "#..........#...........#",
    "#..........#...........#",
    "#..........#...........#",
    "#..........#...........#",
    "########################",
};

static void test_grid() {
  std::printf("grid\n");
  const Ascii a(kTwoRooms);
  GridMap m = a.map();
  CHECK(m.valid());
  CHECK(m.clearance(Ascii::at(5, 5)) > 1.5);
  CHECK(m.clearance(Ascii::at(0, 0)) == 0.0);
  // 문 가운데: 문 폭 1 m 의 절반쯤
  const double door = m.clearance({5.75, 3.0});
  CHECK(door > 0.35 && door < 0.65);
  CHECK(m.sight(Ascii::at(2, 5.5), Ascii::at(20, 5.5)));        // 문을 지나서 보인다
  CHECK(!m.sight(Ascii::at(2, 2), Ascii::at(20, 2)));           // 벽에 가린다
  CHECK(m.sight(Ascii::at(13, 7), Ascii::at(21, 7)));           // 낮은 가구 너머는 보인다
  CHECK(!m.open(Ascii::at(13, 7), Ascii::at(21, 7)));           // 하지만 사이가 트여 있지는 않다
  CHECK(m.open(Ascii::at(2, 5.5), Ascii::at(20, 5.5)));
  CHECK(!m.line_clear(Ascii::at(13, 7), Ascii::at(21, 7), 0.3)); // 지나가지는 못한다
  const int id = m.add_keepout({5.75, 3.0}, 0.6);               // 문을 막는다
  CHECK(m.clearance({5.75, 3.0}) == 0.0);
  m.remove_keepout(id);
  CHECK(std::fabs(m.clearance({5.75, 3.0}) - door) < 1e-6);
}

static void test_planner() {
  std::printf("planner\n");
  const Ascii a(kTwoRooms);
  GridMap m = a.map();
  PlanParams p;
  std::vector<Vec2> path;
  double cost = 0.0;
  const Vec2 start = Ascii::at(2, 2), goal = Ascii::at(20, 9);
  CHECK(plan(m, start, goal, p, path, &cost));
  CHECK(path.size() >= 2);
  CHECK(dist(path.front(), start) < 1e-9 && dist(path.back(), goal) < 1e-9);
  CHECK(path_length(path) > dist(start, goal) && path_length(path) < 1.5 * dist(start, goal) + 2.0);
  bool through_door = false;
  for (std::size_t i = 1; i < path.size(); ++i) {
    CHECK(m.line_clear(path[i - 1], path[i], p.radius - 0.06));
    // 문(x = 5.5~6.0, y = 2.5~3.5)을 지나는 선분이 있어야 한다
    const Vec2 u = path[i - 1], v = path[i];
    if ((u.x - 5.75) * (v.x - 5.75) <= 0.0) {
      const double t = std::fabs(v.x - u.x) > 1e-9 ? (5.75 - u.x) / (v.x - u.x) : 0.0;
      const double y = u.y + t * (v.y - u.y);
      through_door = through_door || (y > 2.5 && y < 3.5);
    }
  }
  CHECK(through_door);
  // 문을 막으면 길이 없다
  const int id = m.add_keepout({5.75, 3.0}, 0.8);
  CHECK(!plan(m, start, goal, p, path));
  m.remove_keepout(id);
  // 목표가 가구 안이면 가까운 빈 칸으로 간다
  CHECK(plan(m, start, Ascii::at(17.5, 7), p, path));
  CHECK(dist(path.back(), Ascii::at(17.5, 7)) < p.goal_snap + 0.1);
  CHECK(m.clearance(path.back()) >= p.radius);
  // 그 빈 칸은 가구에 바짝 붙은 칸이 아니라 둘레가 트인 칸이다
  CHECK(m.clearance(path.back()) >= 0.5 * (p.radius + p.comfort) - 0.11);
  // 방문 순서: 모두 들르고, 끝점 가까운 곳을 마지막에 간다
  const std::vector<Vec2> pts = {Ascii::at(20, 9), Ascii::at(3, 9), Ascii::at(20, 2), Ascii::at(8, 2)};
  std::vector<int> unreachable;
  const std::vector<int> order = visit_order(m, Ascii::at(2, 2), Ascii::at(21, 5), pts, p, &unreachable);
  CHECK(order.size() == 4 && unreachable.empty());
  CHECK(order.front() == 1 || order.front() == 3);
  CHECK(order.back() == 0 || order.back() == 2);
}

struct Robot {
  Vec2 pos;
  double yaw = 0.0;
  void move(const Command& c, double dt) {
    pos.x += (c.vx * std::cos(yaw) - c.vy * std::sin(yaw)) * dt;
    pos.y += (c.vx * std::sin(yaw) + c.vy * std::cos(yaw)) * dt;
    yaw = wrap(yaw + c.wz * dt);
  }
};

static void test_follower() {
  std::printf("follower\n");
  const Ascii a(kTwoRooms);
  const GridMap m = a.map();
  PlanParams p;
  std::vector<Vec2> path;
  CHECK(plan(m, Ascii::at(2, 2), Ascii::at(20, 9), p, path));
  PathFollower f;
  f.set_path(path, FollowParams());
  Robot r{Ascii::at(2, 2), -2.0};
  double min_clear = 1e9;
  int steps = 0;
  for (; steps < 5000 && !f.done(); ++steps) {
    r.move(f.update(r.pos, r.yaw), 0.02);
    min_clear = std::min(min_clear, m.clearance(r.pos));
  }
  CHECK(f.done());
  CHECK(dist(r.pos, Ascii::at(20, 9)) < 0.3);
  CHECK(min_clear > 0.2);
  CHECK(steps * 0.02 < 40.0);
  // 점 따라가기 (계단)
  FollowParams wp;
  wp.waypoints = true;
  wp.reach = 0.35;
  f.set_path({{0, 0}, {3, 0}, {3, 1.4}, {0, 1.4}}, wp);
  Robot s{{-0.5, 0.1}, 0.3};
  for (steps = 0; steps < 5000 && !f.done(); ++steps) s.move(f.update(s.pos, s.yaw), 0.02);
  CHECK(f.done());
  CHECK(dist(s.pos, {0, 1.4}) < 0.4);
}

// 층 둘짜리 가짜 건물에서 임무 전체를 돌린다. 불은 가까이에서 보일 때만 감지되고, 물을 3 초 맞으면 꺼진다.
struct FakeFire {
  int floor;
  Vec2 pos;
  double hp = 3.0;
};

static void test_mission() {
  std::printf("mission\n");
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 2;
  cfg.top_floor = 2;
  cfg.return_home = true;
  Mission mission(cfg);
  for (int f = 1; f <= 2; ++f) {
    mission.set_floor_map(f, a.map());
    mission.set_viewpoints(f, {{Ascii::at(3, 8), true, 0}, {Ascii::at(18, 2), true, 0}});
  }
  // 계단은 오른쪽 방의 오른쪽 위에 있다고 치자. 가짜 로봇은 평면에서 움직이므로 점 네 개만 있으면 된다.
  const Vec2 a_foot = Ascii::at(20, 8), a_top = Ascii::at(21.5, 8), b_top = Ascii::at(21.5, 9.5),
             b_foot = Ascii::at(20, 9.5);
  mission.set_stairs(a_foot, a_top, b_top, b_foot);
  const Vec2 home = Ascii::at(1.5, 1.5);
  mission.set_home(home);

  std::vector<FakeFire> fires = {{1, Ascii::at(8, 9)}, {2, Ascii::at(14, 2)}};
  const Vec2 person = Ascii::at(3, 2);                          // 1층 왼쪽 방
  Robot robot{home, 0.0};
  mission.start(1, robot.pos, 0.0);

  const double dt = 0.02;
  int found_fire = 0, fire_out = 0, found_person = 0, floor_done = 0, stairs_done = 0, done = 0, bad = 0;
  double spray_without_target = 0.0;
  Output out;
  for (int step = 0; step < 60000; ++step) {
    const double t = step * dt;
    Input in;
    in.time = t;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.yaw = robot.yaw;
    std::vector<Detection> det;
    in.det_fresh = step % 5 == 0;
    if (in.det_fresh) {
      const GridMap* map = mission.map(mission.floor());
      auto visible = [&](Vec2 p, double range) {
        const Vec2 d = p - robot.pos;
        return norm(d) < range && std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9 && map->sight(robot.pos, p);
      };
      for (const FakeFire& f : fires) {
        if (f.floor == mission.floor() && f.hp > 0.0 && visible(f.pos, 6.0)) {
          det.push_back({Kind::Fire, f.pos.x, f.pos.y, 0.4, 0.5});
        }
      }
      if (mission.floor() == 1 && visible(person, 5.0)) det.push_back({Kind::Person, person.x, person.y, 0.3, 0.4});
    }
    in.det = det.data();
    in.n_det = static_cast<int>(det.size());
    out = mission.step(in);
    robot.move(out.cmd, dt);
    if (out.spray) {
      bool hit = false;
      for (FakeFire& f : fires) {
        const Vec2 d = f.pos - robot.pos;
        const double aim = wrap(std::atan2(d.y, d.x) - (robot.yaw + out.pan));
        if (f.floor == mission.floor() && norm(d) < 4.0 && std::fabs(aim) < 0.2) {
          f.hp -= dt;
          hit = true;
        }
      }
      if (!hit) spray_without_target += dt;
    }
    Event e;
    while (mission.poll_event(e)) {
      switch (e.type) {
        case EventType::FireFound: ++found_fire; break;
        case EventType::FireOut: ++fire_out; break;
        case EventType::PersonFound: ++found_person; break;
        case EventType::FloorDone: ++floor_done; break;
        case EventType::StairsDone: ++stairs_done; break;
        case EventType::MissionDone: ++done; break;
        case EventType::Failed:
        case EventType::FireGiveUp:
        case EventType::ViewpointSkipped:
        case EventType::Stuck: ++bad; break;
        default: break;
      }
    }
    if (out.state == State::Done || out.state == State::Failed) break;
  }
  CHECK(out.state == State::Done);
  CHECK(found_fire == 2);
  CHECK(fire_out == 2);
  CHECK(found_person == 1);
  CHECK(floor_done == 2);
  CHECK(stairs_done == 2);                                      // 올라갈 때 한 번, 내려올 때 한 번
  CHECK(done == 1);
  CHECK(bad == 0);
  CHECK(fires[0].hp <= 0.0 && fires[1].hp <= 0.0);
  CHECK(spray_without_target < 3.0);
  CHECK(dist(robot.pos, home) < 0.5);
  CHECK(mission.floor() == 1);
  int extinguished = 0;
  for (const Object& o : mission.objects()) extinguished += o.kind == Kind::Fire && o.status == Status::Extinguished;
  CHECK(extinguished == 2);
  // 사람 둘레는 접근 금지 구역이 되었다
  CHECK(mission.map(1)->clearance(person) == 0.0);
}

static void test_fall_and_aim() {
  std::printf("fall, aim\n");
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 1;
  cfg.top_floor = 1;
  Mission mission(cfg);
  mission.set_floor_map(1, a.map());
  mission.set_viewpoints(1, {{Ascii::at(18, 2), true, 0}});
  mission.set_home(Ascii::at(2, 2));
  mission.start(1, Ascii::at(2, 2), 0.0);
  Input in;
  in.x = 1.25;
  in.y = 1.25;
  in.up_z = 0.1;
  CHECK(mission.step(in).state == State::Failed);
  // 곧게 겨눌 때: 아래에 있는 표적은 아래로 (+)
  CHECK(Mission::aim_tilt(2.0, -0.3, 0.0) > 0.0);
  // 포물선: 같은 높이의 표적은 위로 (-) 겨눠야 하고, 쏜 물이 실제로 그 거리에 떨어져야 한다
  const double v = 6.0, d = 2.5;
  const double tilt = Mission::aim_tilt(d, 0.0, v);
  CHECK(tilt < 0.0);
  const double th = -tilt;
  CHECK(std::fabs(v * v * std::sin(2.0 * th) / 9.81 - d) < 1e-6);
  CHECK(std::fabs(Mission::aim_tilt(100.0, 0.0, v) + kPi / 4.0) < 1e-9);    // 닿지 않으면 45도
  CHECK(hd_abi_version() == HD_ABI_VERSION);
}

int main() {
  test_grid();
  test_planner();
  test_follower();
  test_mission();
  test_fall_and_aim();
  if (g_failed != 0) {
    std::printf("%d check(s) failed\n", g_failed);
    return 1;
  }
  std::printf("all tests passed\n");
  return 0;
}
