// hotdog_core 단위 시험. 시뮬레이터 없이, 평면 위를 미끄러지는 가짜 로봇으로 임무 상태기계까지 돌려 본다.
#include <algorithm>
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
#include "hotdog/scout.hpp"
#include "hotdog/water.hpp"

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
  wp.reach = 0.25;
  f.set_path({{0, 0}, {3, 0}, {3, 1.4}, {0, 1.4}}, wp);
  Robot s{{-0.5, 0.1}, 0.3};
  double off_line = 0.0;      // 모퉁이를 돌고 0.75 m 지난 뒤부터(계단 첫 단) 마지막 선에서 벗어난 거리
  bool slowed = false;
  for (steps = 0; steps < 5000 && !f.done(); ++steps) {
    const Command c = f.update(s.pos, s.yaw);
    if (c.vx != 0.0 && std::fabs(c.vx - wp.speed) > 1e-9) slowed = true;
    s.move(c, 0.02);
    if (f.index() == 3 && s.pos.x < 2.25) off_line = std::max(off_line, std::fabs(s.pos.y - 1.4));
  }
  CHECK(f.done());
  CHECK(dist(s.pos, {0, 1.4}) < 0.3);
  CHECK(off_line < 0.1);
  CHECK(!slowed);             // 서 있거나 제 속도이거나: 느린 명령은 내지 않는다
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

// 갈 층을 정해 준 임무: 층 셋 가운데 3층만 수색한다. 1 · 2층은 계단만 지나가고, 2층에서 3층으로 가는 계단에
// 불이 있어 계단 앞에서 올려다보고 끈 다음에 올라간다.
static void test_mission_targets() {
  std::printf("mission targets\n");
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 3;
  cfg.top_floor = 3;
  cfg.return_home = true;
  Mission mission(cfg);
  for (int f = 1; f <= 3; ++f) {
    mission.set_floor_map(f, a.map());
    mission.set_viewpoints(f, {{Ascii::at(3, 8), true, 0}, {Ascii::at(18, 2), true, 0}});
  }
  const Vec2 a_foot = Ascii::at(20, 8), a_top = Ascii::at(21.5, 8), b_top = Ascii::at(21.5, 9.5),
             b_foot = Ascii::at(20, 9.5);
  mission.set_stairs(a_foot, a_top, b_top, b_foot);
  mission.set_stair_zone(Ascii::at(20.8, 7.0), Ascii::at(22.5, 10.4));
  const Vec2 home = Ascii::at(1.5, 1.5);
  mission.set_home(home);
  mission.set_targets({3, 3});
  CHECK(mission.targets().size() == 1);

  std::vector<FakeFire> fires = {{2, Ascii::at(21.6, 8.1)}, {3, Ascii::at(14, 2)}};      // 앞의 것이 계단의 불
  Robot robot{home, 0.0};
  mission.start(1, robot.pos, 0.0);

  const double dt = 0.02;
  int found_fire = 0, fire_out = 0, floor_start = 0, floor_done = 0, stairs_start = 0, done = 0, bad = 0;
  bool climbed_through_fire = false, sprayed_on_stairs_floor = false;
  double stair_fire_from = -1.0;       // 계단의 불을 끄기 시작한 자리에서 a_foot 까지의 거리
  Output out;
  for (int step = 0; step < 90000; ++step) {
    Input in;
    in.time = step * dt;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.yaw = robot.yaw;
    std::vector<Detection> det;
    in.det_fresh = step % 5 == 0;
    if (in.det_fresh) {
      for (const FakeFire& f : fires) {
        const Vec2 d = f.pos - robot.pos;
        if (f.floor == mission.floor() && f.hp > 0.0 && norm(d) < 6.0 &&
            std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9) {
          det.push_back({Kind::Fire, f.pos.x, f.pos.y, 0.4, 0.5});
        }
      }
    }
    in.det = det.data();
    in.n_det = static_cast<int>(det.size());
    out = mission.step(in);
    robot.move(out.cmd, dt);
    if (out.spray) {
      for (FakeFire& f : fires) {
        const Vec2 d = f.pos - robot.pos;
        const double aim = wrap(std::atan2(d.y, d.x) - (robot.yaw + out.pan));
        if (f.floor == mission.floor() && norm(d) < 4.0 && std::fabs(aim) < 0.2) f.hp -= dt;
      }
      if (mission.floor() == 2) {
        sprayed_on_stairs_floor = true;
        if (stair_fire_from < 0.0) stair_fire_from = dist(robot.pos, a_foot);
      }
    }
    Event e;
    while (mission.poll_event(e)) {
      switch (e.type) {
        case EventType::FireFound: ++found_fire; break;
        case EventType::FireOut: ++fire_out; break;
        case EventType::FloorStart: ++floor_start; CHECK(e.floor == 3); break;
        case EventType::FloorDone: ++floor_done; break;
        case EventType::StairsStart:
          ++stairs_start;
          if (e.floor == 2 && stairs_start == 2 && fires[0].hp > 0.0) climbed_through_fire = true;
          break;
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
  CHECK(floor_start == 1 && floor_done == 1);                   // 3층만 수색했다
  CHECK(found_fire == 2 && fire_out == 2);
  CHECK(sprayed_on_stairs_floor && !climbed_through_fire);      // 계단의 불을 끄고 나서 올라갔다
  CHECK(stair_fire_from >= 0.0 && stair_fire_from < 0.3);       // 계단 앞에 선 채로 껐다 (계단실로 다가가지 않는다)
  CHECK(stairs_start == 3);                                     // 1→2, 2→3, 그리고 내려올 때 한 번
  CHECK(done == 1 && bad == 0);
  CHECK(dist(robot.pos, home) < 0.5 && mission.floor() == 1);
  for (const Object& o : mission.objects()) {
    if (o.kind == Kind::Fire) CHECK(o.status == Status::Extinguished && o.stairs == (o.floor == 2));
  }
}

// 큰불 하나를 멀리서 양쪽 끝만 번갈아 보면 중심 어림이 1.4 m 떨어져 불 둘로 세게 된다. 다가가서 온전히 보이면
// 둘을 하나로 합쳐야 한다. 합치지 않으면 헛짚은 쪽을 끄러 갔다가 불이 안 보여 포기한 것으로 남는다.
static void test_merge_fires() {
  std::printf("merge fires\n");
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 1;
  cfg.top_floor = 1;
  Mission mission(cfg);
  mission.set_floor_map(1, a.map());
  mission.set_viewpoints(1, {{Ascii::at(3, 8), true, 0}, {Ascii::at(18, 2), true, 0}});
  const Vec2 home = Ascii::at(1.5, 1.5);
  mission.set_home(home);
  FakeFire fire{1, Ascii::at(19, 8.5)};                         // 오른쪽 방 안쪽
  const double full_size = 1.15, part_size = 0.5;
  Robot robot{home, 0.0};
  mission.start(1, robot.pos, 0.0);

  const double dt = 0.02;
  int found_fire = 0, merged = 0, merged_id = 0, fire_out = 0, done = 0, bad = 0, far_views = 0;
  std::size_t most_fires = 0;
  Output out;
  for (int step = 0; step < 60000; ++step) {
    Input in;
    in.time = step * dt;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.yaw = robot.yaw;
    std::vector<Detection> det;
    in.det_fresh = step % 5 == 0;
    const Vec2 d = fire.pos - robot.pos;
    if (in.det_fresh && fire.hp > 0.0 && norm(d) < 6.0 && std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9 &&
        mission.map(1)->sight(robot.pos, fire.pos)) {
      if (norm(d) > 3.0) {                                      // 멀리서는 한쪽 끝만 보인다: 처음에는 위쪽, 그 뒤로는 아래쪽
        const double off = far_views++ < 5 ? 0.7 : -0.7;
        det.push_back({Kind::Fire, fire.pos.x, fire.pos.y + off, 0.4, part_size});
      } else {
        det.push_back({Kind::Fire, fire.pos.x, fire.pos.y, 0.4, full_size});
      }
    }
    in.det = det.data();
    in.n_det = static_cast<int>(det.size());
    out = mission.step(in);
    robot.move(out.cmd, dt);
    if (out.spray) {
      const double aim = wrap(std::atan2(d.y, d.x) - (robot.yaw + out.pan));
      if (norm(d) < 4.0 && std::fabs(aim) < 0.2) fire.hp -= dt;
    }
    std::size_t fires = 0;
    for (const Object& o : mission.objects()) fires += o.kind == Kind::Fire;
    most_fires = std::max(most_fires, fires);
    Event e;
    while (mission.poll_event(e)) {
      switch (e.type) {
        case EventType::FireFound: ++found_fire; break;
        case EventType::FireMerged: ++merged; merged_id = e.id; break;
        case EventType::FireOut: ++fire_out; break;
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
  CHECK(out.state == State::Done && done == 1);
  CHECK(found_fire == 2 && most_fires == 2);                    // 처음에는 둘로 셌다
  CHECK(merged == 1);
  CHECK(fire_out == 1 && bad == 0);                             // 하나로 합쳐서 한 번 껐고, 포기한 것이 없다
  CHECK(fire.hp <= 0.0);
  int fires = 0;
  for (const Object& o : mission.objects()) {
    if (o.kind != Kind::Fire) continue;
    ++fires;
    CHECK(o.id != merged_id);
    CHECK(o.status == Status::Extinguished);
    CHECK(dist(o.pos, fire.pos) < 0.3 && std::fabs(o.size - full_size) < 1e-9);
  }
  CHECK(fires == 1);
  // 헛짚은 자리의 접근 금지 구역도 풀렸다 (꺼진 불 둘레는 다시 다닐 수 있다)
  CHECK(mission.map(1)->clearance({fire.pos.x, fire.pos.y + 0.7}) > 0.0);
  CHECK(mission.map(1)->clearance({fire.pos.x, fire.pos.y - 0.7}) > 0.0);
}

// 계단 위에서 굳는 가짜 로봇: 굳으면 움직이라는 명령을 듣지 않고, 서 있으라는 명령을 0.5초 받아야 풀린다.
// thaws 가 false 면 끝내 풀리지 않는다.
static void run_stairs_stall(bool thaws, int& stalls, State& end) {
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 2;
  cfg.top_floor = 2;
  cfg.return_home = false;
  Mission mission(cfg);
  for (int f = 1; f <= 2; ++f) {
    mission.set_floor_map(f, a.map());
    mission.set_viewpoints(f, {{Ascii::at(18, 2), true, 0}});
  }
  const Vec2 a_foot = Ascii::at(20, 8), a_top = Ascii::at(21.5, 8), b_top = Ascii::at(21.5, 9.5),
             b_foot = Ascii::at(20, 9.5);
  mission.set_stairs(a_foot, a_top, b_top, b_foot);
  mission.set_home(Ascii::at(1.5, 1.5));
  Robot robot{Ascii::at(1.5, 1.5), 0.0};
  mission.start(1, robot.pos, 0.0);

  const double dt = 0.02;
  bool on_stairs = false, frozen = false, froze_once = false;
  double still = 0.0;
  stalls = 0;
  Output out;
  for (int step = 0; step < 60000; ++step) {
    Input in;
    in.time = step * dt;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.yaw = robot.yaw;
    out = mission.step(in);
    Event e;
    while (mission.poll_event(e)) {
      if (e.type == EventType::StairsStart) on_stairs = true;
      if (e.type == EventType::StairsDone) on_stairs = false;
      if (e.type == EventType::StairsStall) ++stalls;
    }
    if (on_stairs && !froze_once && dist(robot.pos, a_foot) > 0.6) frozen = froze_once = true;
    const bool rest = std::fabs(out.cmd.vx) < 1e-9 && std::fabs(out.cmd.vy) < 1e-9 && std::fabs(out.cmd.wz) < 1e-9;
    if (frozen) {
      still = rest ? still + dt : 0.0;
      if (thaws && still >= 0.5) frozen = false;
    } else {
      robot.move(out.cmd, dt);
    }
    if (out.state == State::Done || out.state == State::Failed) break;
  }
  end = out.state;
}

// 문 옆 벽 뒤의 큰불을 문설주 너머로 한쪽 끝만 보고 멈추면, 보이는 끝만 겨누게 되고 물은 불에 닿지 않는다.
// 그대로 두면 물을 쏘다가 시간이 다 되어 포기한다. 오래 쏴도 불이 그대로면 불이 온전히 보이는 자리로 옮겨서 꺼야 한다.
static void test_restand() {
  std::printf("restand\n");
  const Ascii a(kTwoRooms);
  MissionConfig cfg;
  cfg.floors = 1;
  cfg.top_floor = 1;
  Mission mission(cfg);
  mission.set_floor_map(1, a.map());
  mission.set_viewpoints(1, {{Ascii::at(8, 3), true, 0}});
  const Vec2 home = Ascii::at(1.5, 1.5);
  mission.set_home(home);
  FakeFire fire{1, Ascii::at(13, 9)};                           // 오른쪽 방, 문 위쪽 벽 바로 뒤
  const double full_size = 1.0, part_size = 0.3, half = 0.6;
  Robot robot{home, 0.0};
  mission.start(1, robot.pos, 0.0);

  const double dt = 0.02;
  int found_fire = 0, fire_out = 0, done = 0, bad = 0, moved = 0;
  double part_spray = 0.0, longest_spray = 0.0, spray_t0 = -1.0;
  State prev = State::Idle;
  Output out;
  for (int step = 0; step < 60000; ++step) {
    Input in;
    in.time = step * dt;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.yaw = robot.yaw;
    const GridMap* map = mission.map(1);
    const Vec2 lo = fire.pos + Vec2{0.0, -half}, hi = fire.pos + Vec2{0.0, half};
    auto visible = [&](Vec2 p) {
      const Vec2 d = p - robot.pos;
      return norm(d) < 6.0 && std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9 && map->sight(robot.pos, p);
    };
    const bool whole = visible(fire.pos) && visible(lo) && visible(hi);
    std::vector<Detection> det;
    in.det_fresh = step % 5 == 0;
    if (in.det_fresh && fire.hp > 0.0) {
      if (whole) {
        det.push_back({Kind::Fire, fire.pos.x, fire.pos.y, 0.4, full_size});
      } else if (visible(lo)) {                                 // 문설주 너머로 아래쪽 끝만 보인다
        det.push_back({Kind::Fire, lo.x, lo.y, 0.4, part_size});
      }
    }
    in.det = det.data();
    in.n_det = static_cast<int>(det.size());
    out = mission.step(in);
    robot.move(out.cmd, dt);
    if (out.spray) {
      const Vec2 d = fire.pos - robot.pos;
      const double aim = wrap(std::atan2(d.y, d.x) - (robot.yaw + out.pan));
      if (whole && norm(d) < 4.0 && std::fabs(aim) < 0.2) {
        fire.hp -= dt;                                          // 온전히 보이는 자리에서 가운데를 겨눠야 꺼진다
      } else {
        part_spray += dt;
      }
      if (spray_t0 < 0.0) spray_t0 = in.time;
      longest_spray = std::max(longest_spray, in.time - spray_t0);
    } else {
      spray_t0 = -1.0;
    }
    if (prev == State::Extinguish && out.state == State::Approach) ++moved;
    prev = out.state;
    Event e;
    while (mission.poll_event(e)) {
      switch (e.type) {
        case EventType::FireFound: ++found_fire; break;
        case EventType::FireOut: ++fire_out; break;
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
  std::printf("  moved %d, sprayed off target %.1f s, longest spray %.1f s\n", moved, part_spray, longest_spray);
  CHECK(out.state == State::Done && done == 1);
  CHECK(part_spray > 10.0);                                     // 처음에는 한쪽 끝만 보이는 자리에서 쐈다
  CHECK(moved >= 1);                                            // 그러다 자리를 옮겼다
  CHECK(longest_spray < 30.0);                                  // 시간이 다 되도록 한자리에서 쏘지 않았다
  CHECK(fire_out == 1 && bad == 0 && fire.hp <= 0.0);
}

static void test_stairs_stall() {
  std::printf("stairs stall\n");
  int stalls = 0;
  State end = State::Idle;
  run_stairs_stall(true, stalls, end);
  CHECK(end == State::Done);                 // 잠깐 섰다가 풀려서 임무를 마친다
  CHECK(stalls == 1);
  run_stairs_stall(false, stalls, end);
  CHECK(end == State::Failed);               // 끝내 안 풀리면 계단 시간 한도에서 끝낸다
  CHECK(stalls >= 5 && stalls <= 13);        // 60초 동안 (4초 기다림 + 1초 섬) 을 되풀이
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

// 물 구슬을 steps 걸음 날린다. 처음 spray_steps 걸음 동안 쏜다. 세계는 바닥(z = 0)과, wall_x 가 0 보다 크면
// x = wall_x 에 선 벽이다. 날고 있던 알갱이 수의 최댓값을 돌려준다.
static int run_jet(WaterJet& jet, int steps, int spray_steps, Vec3 nozzle, Vec3 dir, double wall_x = -1.0) {
  int most = 0;
  for (int i = 0; i < steps; ++i) {
    const int n = jet.begin(0.02, i < spray_steps, nozzle, dir);
    std::vector<double> frac(static_cast<std::size_t>(n), -1.0), normal(static_cast<std::size_t>(3 * n), 0.0);
    for (int k = 0; k < n; ++k) {
      Vec3 a, b;
      jet.segment(k, a, b);
      const std::size_t j = static_cast<std::size_t>(k);
      if (wall_x > 0.0 && a.x < wall_x && b.x >= wall_x) {
        frac[j] = (wall_x - a.x) / (b.x - a.x);
        normal[3 * j] = -1.0;
      } else if (b.z < 0.0) {
        frac[j] = a.z / (a.z - b.z);
        normal[3 * j + 2] = 1.0;
      }
    }
    jet.end(frac.data(), normal.data());
    most = std::max(most, jet.alive());
  }
  return most;
}

static void test_water() {
  std::printf("water\n");
  // 선분이 불의 원기둥에 들어가는 곳
  FireVolume f;
  f.base = {3.0, 0.0, 0.0};
  f.radius = 0.3;
  f.height = 0.8;
  double t = -1.0;
  CHECK(enters({0, 0, 0.4}, {6, 0, 0.4}, f, 1.0, t) && std::fabs(t - 2.7 / 6.0) < 1e-9);
  CHECK(!enters({0, 0, 0.4}, {6, 0, 0.4}, f, 0.4, t));                  // 벽이 먼저 막았다
  CHECK(!enters({0, 0, 1.0}, {6, 0, 1.0}, f, 1.0, t));                  // 위로 지나간다
  CHECK(!enters({0, 0.5, 0.4}, {6, 0.5, 0.4}, f, 1.0, t));              // 옆으로 지나간다
  CHECK(enters({3, 0.1, 2.0}, {3, 0.1, 0.0}, f, 1.0, t) && std::fabs(t - 0.6) < 1e-9);   // 위에서 떨어진다
  CHECK(enters({3, 0, 0.2}, {3.1, 0, 0.2}, f, 1.0, t) && t == 0.0);     // 안에서 시작한다

  // 흩어짐 없이 쏜 물은 조준 계산이 말한 곳을 지난다: 표적 둘레의 작은 원기둥에 모두 맞아야 한다
  WaterParams p;
  p.spread = 0.0;
  p.speed_jitter = 0.0;
  p.steam_every = 0;
  p.splash = 0;
  const Vec3 nozzle{0.0, 0.0, 0.45};
  for (const double d : {1.5, 2.4, 3.5}) {
    const double dz = -0.25;
    const double tilt = Mission::aim_tilt(d, dz, p.speed);
    WaterJet jet(p);
    const int id = jet.add_fire({d, 0.0, nozzle.z + dz - 0.04}, 0.04, 0.08, 1000.0);
    run_jet(jet, 120, 50, nozzle, {std::cos(tilt), 0.0, -std::sin(tilt)});
    CHECK(jet.stats().fired >= 89 && jet.stats().fired <= 90);          // 1 초에 90 개
    CHECK(jet.stats().hit_fire == jet.stats().fired);
    CHECK(std::fabs(jet.fire(id).hp - (1000.0 - p.damage * static_cast<double>(jet.stats().fired))) < 1e-9);
    CHECK(jet.fire(id).hits == jet.stats().fired);
    CHECK(jet.alive() == 0);
  }

  // 벽이 사이에 있으면 불은 그대로고, 물방울이 튀었다가 사라진다
  const double tilt = Mission::aim_tilt(2.4, -0.25, p.speed);
  const Vec3 dir{std::cos(tilt), 0.0, -std::sin(tilt)};
  WaterParams splashy = p;
  splashy.splash = 2;
  WaterJet blocked(splashy);
  const int behind = blocked.add_fire({2.4, 0.0, 0.0}, 0.3, 0.8, 100.0);
  const int most = run_jet(blocked, 120, 30, nozzle, dir, 1.0);
  CHECK(blocked.fire(behind).hp == 100.0);
  CHECK(blocked.stats().hit_fire == 0 && blocked.stats().hit_world == blocked.stats().fired);
  CHECK(most > 10);                                                      // 튄 물방울까지 날고 있었다
  CHECK(blocked.alive() == 0);
  CHECK(blocked.hit_fires().empty());

  // 꺼진 불은 물을 더 받지 않고, 그 뒤의 구슬은 바닥에 떨어진다. 맞은 구슬 일부는 김이 된다
  WaterParams strong = p;
  strong.damage = 5.0;
  strong.steam_every = 2;
  WaterJet out(strong);
  const int small = out.add_fire({2.4, 0.0, 0.0}, 0.3, 0.8, 20.0);
  run_jet(out, 30, 30, nozzle, dir);
  CHECK(out.fire(small).hp <= 0.0 && out.fire(small).hits == 4);
  bool steam = false;
  for (const Particle& q : out.particles()) steam = steam || (q.alive && q.kind == ParticleKind::Steam);
  CHECK(steam);
  run_jet(out, 120, 0, nozzle, dir);
  CHECK(out.stats().hit_fire == 4 && out.stats().hit_world == out.stats().fired - 4);
  CHECK(out.stats().on_target_time > 0.0 && out.stats().on_target_time < out.stats().spray_time);
  CHECK(out.alive() == 0);

  // 흩어짐이 있으면 표적 둘레에 퍼지지만 사람 키만 한 불은 거의 다 맞는다
  WaterJet wide{WaterParams{}};
  wide.add_fire({2.4, 0.0, 0.0}, 0.3, 0.8, 1e9);
  run_jet(wide, 200, 100, nozzle, dir);
  CHECK(wide.stats().fired > 100 && wide.stats().hit_fire > wide.stats().fired * 9 / 10);

  // C 인터페이스
  hd_water_config c;
  hd_water_default_config(&c);
  CHECK(c.speed == p.speed && c.max_particles == p.max_particles);
  hd_water* w = hd_water_create(&c);
  const int fid = hd_water_add_fire(w, 2.4, 0.0, 0.0, 0.3, 0.8, 100.0);
  const double nz[3] = {nozzle.x, nozzle.y, nozzle.z}, dr[3] = {dir.x, dir.y, dir.z};
  std::vector<double> seg(6 * 400), xyz(3 * 400), frac(400, -1.0);
  std::vector<int32_t> kind(400), ids(8);
  int hits = 0;
  for (int i = 0; i < 60; ++i) {
    const int n = hd_water_begin(w, 0.02, 1, nz, dr, nullptr, seg.data(), 400);
    hd_water_end(w, frac.data(), nullptr, n);
    hits += hd_water_hit_fires(w, ids.data(), 8);
  }
  hd_water_stats st;
  hd_water_get_stats(w, &st);
  CHECK(st.fired > 100 && st.hit_fire > 0 && hits > 0 && ids[0] == fid);
  CHECK(hd_water_fire_hp(w, fid) < 100.0);
  CHECK(hd_water_particles(w, xyz.data(), kind.data(), 400) > 0);
  hd_water_clear(w);
  CHECK(hd_water_particles(w, xyz.data(), kind.data(), 400) == 0);
  hd_water_destroy(w);
  CHECK(hd_sizeof(7) == static_cast<int>(sizeof(hd_water_config)) && hd_sizeof(8) == static_cast<int>(sizeof(hd_water_stats)));
}

// 정찰 드론: 점 하나가 목표로 곧게 날아간다고 치고, 외벽 앞에서 높이가 비슷할 때만 그 층의 것이 보인다고 친다.
static void test_scout() {
  std::printf("scout\n");
  ScoutConfig cfg;
  Scout scout(cfg);
  CHECK(scout.state() == ScoutState::Idle);
  const Vec2 pad{22.4, -6.0};
  scout.start(pad, 0.0);
  struct Thing {
    Kind kind;
    double x, y;
    int floor;
    bool outside;
  };
  const std::vector<Thing> things = {
      {Kind::Fire, 5.0, 3.0, 6, false},   {Kind::Fire, 15.0, 2.0, 6, false},   {Kind::Smoke, 5.3, 2.8, 6, false},
      {Kind::Fire, 20.0, 4.0, 8, false},  {Kind::Person, 8.0, 2.0, 3, false},  {Kind::Person, 12.0, 7.0, 11, false},
      {Kind::Smoke, 6.0, -0.5, 6, true}};
  double x = pad.x, y = pad.y, z = 0.0, t = 0.0, last_progress = 0.0;
  const double dt = 0.02;
  bool monotone = true, ghost_sent = false;
  std::vector<ScoutState> states;
  ScoutOutput out;
  for (int tick = 0; t < 200.0 && !scout.scan_done(); ++tick, t += dt) {
    std::vector<ScoutDetection> det;
    const bool fresh = tick % 10 == 0;                    // 인식은 5 Hz
    if (fresh) {
      for (const Thing& th : things) {
        const double tz = (th.floor - 1) * cfg.floor_height + 1.2;
        const bool roof = th.floor > cfg.floors;
        const bool visible = roof ? (y > 0.0 && z > tz) : (y < -5.0 && std::abs(z - tz) < 4.0);
        if (!visible) continue;
        ScoutDetection d;
        const double jitter = 0.25 * std::sin(0.7 * tick + th.x);      // 볼 때마다 위치 어림이 조금 흔들린다
        d.kind = th.kind;
        d.x = th.x + jitter, d.y = th.y - jitter, d.z = tz, d.size = 0.6;
        d.floor = th.floor;
        d.outside = th.outside;
        if (th.outside && z > tz + 1.0) d.floor = th.floor + 1;        // 위에서 보면 아래가 가려 한 층 높게 보인다
        if (th.outside && z > tz + 3.0) d.floor = 0;                   // 아래쪽이 그림 밖으로 잘렸다
        det.push_back(d);
      }
      if (!ghost_sent && z > 4.0) {                       // 한 번만 보이는 헛것
        ScoutDetection g;
        g.kind = Kind::Fire, g.x = 10.0, g.y = 3.0, g.z = 3.5, g.size = 0.4, g.floor = 2;
        det.push_back(g);
        ghost_sent = true;
      }
    }
    ScoutInput in;
    in.time = t, in.x = x, in.y = y, in.z = z;
    in.det = det.data(), in.n_det = static_cast<int>(det.size()), in.det_fresh = fresh;
    out = scout.step(in);
    if (states.empty() || states.back() != out.state) states.push_back(out.state);
    if (out.progress + 1e-9 < last_progress) monotone = false;
    last_progress = out.progress;
    CHECK(std::abs(out.yaw - kPi / 2) < 1e-9);
    const double dx = out.x - x, dy = out.y - y, dz = out.z - z;
    const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double step = std::min(d, out.speed * dt);
    if (d > 1e-9) x += dx / d * step, y += dy / d * step, z += dz / d * step;
    CHECK(z < cfg.floors * cfg.floor_height + cfg.roof_height + 0.5);
    if (y > -1.0) CHECK(z > cfg.floors * cfg.floor_height + 2.0);       // 건물 위는 옥상보다 넉넉히 높이 지난다
  }
  CHECK(scout.scan_done());
  CHECK(t < 60.0);                                        // 열 층과 옥상을 한 바퀴 도는 데 1분이 안 걸린다
  CHECK(monotone);
  CHECK(last_progress > 0.999);
  const std::vector<ScoutState> expect = {ScoutState::Takeoff, ScoutState::Ascend, ScoutState::Roof,
                                          ScoutState::Descend, ScoutState::Watch};
  CHECK(states == expect);
  CHECK((scout.fire_floors() == std::vector<int>{6, 8}));
  int fires = 0, people = 0, smokes = 0, plumes = 0, unconfirmed = 0, plume_floor = -1, roof_people = 0;
  for (const Sighting& s : scout.sightings()) {
    if (!s.confirmed) {
      ++unconfirmed;
      CHECK(s.floor == 2);
      continue;
    }
    if (s.outside) ++plumes, plume_floor = s.floor;
    else if (s.kind == Kind::Fire) ++fires;
    else if (s.kind == Kind::Person) ++people, roof_people += s.floor == cfg.floors + 1;
    else ++smokes;
  }
  CHECK(fires == 3);              // 6층의 두 불은 따로, 흔들리는 어림은 하나로
  CHECK(smokes == 1);
  CHECK(people == 2);
  CHECK(roof_people == 1);
  CHECK(plumes == 1);
  CHECK(plume_floor == 6);        // 위에서는 7층으로 보였지만 가장 낮게 본 층을 믿는다
  CHECK(unconfirmed == 1);        // 한 번만 보인 헛것은 믿지 않는다
  const std::vector<FloorSummary> sum = scout.summary();
  CHECK(sum.size() == 4);         // 3층(사람), 6층, 8층, 옥상
  for (const FloorSummary& f : sum) {
    if (f.floor == 6) CHECK(f.fires == 2 && f.smokes == 1 && f.plumes == 1 && f.people == 0);
    if (f.floor == 8) CHECK(f.fires == 1);
    CHECK(f.floor != 2);
  }
  int floor_events = 0, done_events = 0;
  ScoutEvent e;
  while (scout.poll_event(e)) {
    floor_events += e.type == ScoutEventType::FireFloor;
    done_events += e.type == ScoutEventType::ScanDone;
  }
  CHECK(floor_events == 2);
  CHECK(done_events == 1);
  // 정찰이 끝나면 불이 난 층들의 가운데 높이에서 지켜본다. 그 뒤에 새로 보인 불은 화재 층을 바꾸지 않는다.
  CHECK(std::abs(out.y + cfg.watch_distance) < 1e-9);
  CHECK(std::abs(out.z - 0.5 * ((6 - 0.5) + (8 - 0.5)) * cfg.floor_height) < 1e-6);
  for (int k = 0; k < 10; ++k) {
    ScoutDetection late;
    late.kind = Kind::Fire, late.x = 12.0, late.y = 3.0, late.z = 9.0, late.size = 0.5, late.floor = 4;
    ScoutInput in;
    in.time = t + 0.2 * k, in.x = x, in.y = y, in.z = z;
    in.det = &late, in.n_det = 1, in.det_fresh = true;
    scout.step(in);
  }
  CHECK((scout.fire_floors() == std::vector<int>{6, 8}));
  CHECK(scout.sightings().back().confirmed && scout.sightings().back().floor == 4);
  // 추적 번호가 붙은 사람은 걸어서 다른 자리, 다른 층에서 다시 보여도 한 사람이다. 번호가 다르면 가까이 있어도 두 사람이다
  const std::size_t before = scout.sightings().size();
  for (int k = 0; k < 12; ++k) {
    ScoutDetection walker[2];
    walker[0].kind = Kind::Person, walker[0].size = 0.35, walker[0].track = 7;
    walker[0].x = 3.0 + 0.5 * k, walker[0].y = 2.0, walker[0].floor = k < 6 ? 5 : 4, walker[0].z = 2.7 * walker[0].floor - 1.5;
    walker[1] = walker[0];
    walker[1].x += 0.3, walker[1].track = 8;
    ScoutInput in;
    in.time = t + 3.0 + 0.2 * k, in.x = x, in.y = y, in.z = z;
    in.det = walker, in.n_det = 2, in.det_fresh = true;
    scout.step(in);
  }
  CHECK(scout.sightings().size() == before + 2);
  const Sighting& w = scout.sightings()[before];
  CHECK(w.track == 7 && w.floor == 4 && std::abs(w.x - 8.5) < 1e-9 && w.confirmed);
}

// 로봇 두 대. 층 여섯짜리 가짜 건물에서 저마다 맡은 층을 수색하고 돌아온다. 가짜 로봇은 평면에서 움직이는 점이라
// 서로 부딪치지 않으므로, 여기서는 규칙이 지켜졌는지를 센다: 계단의 같은 구간을 둘이 함께 쓰지 않았는가, 계단에서
// 마주 서지 않았는가, 같은 층에서 너무 가까이 붙지 않았는가. stale 이면 서로의 소식이 한 틱 늦게 온다.
struct TeamResult {
  bool done = false;
  double time = 0.0, finish[2] = {0.0, 0.0};
  int yields = 0, bad = 0, fires_out = 0, overlap_ticks = 0, stair_clash = 0, close_ticks = 0, retreat_ticks = 0;
  double min_gap = 1e9;
};

static TeamResult run_team(const std::vector<std::vector<int>>& targets, std::vector<FakeFire> fires, bool stale,
                           double start_gap, bool with_peers = true, bool trace = false, double front = 1.2) {
  const int floors = 6, n = static_cast<int>(targets.size());
  const Ascii a(kTwoRooms);
  const Vec2 a_foot = Ascii::at(20, 8), a_top = Ascii::at(21.5, 8), b_top = Ascii::at(21.5, 9.5),
             b_foot = Ascii::at(20, 9.5);
  const Vec2 homes[2] = {Ascii::at(1.5, 1.5), Ascii::at(1.5, 4.5)};
  std::vector<Mission> missions;
  std::vector<Robot> robots;
  for (int i = 0; i < n; ++i) {
    MissionConfig cfg;
    cfg.floors = floors;
    cfg.top_floor = floors;
    cfg.return_home = true;
    cfg.id = i;
    cfg.front_radius = front;
    missions.emplace_back(cfg);
    Mission& m = missions.back();
    for (int f = 1; f <= floors; ++f) {
      m.set_floor_map(f, a.map());
      m.set_viewpoints(f, {{Ascii::at(3, 8), true, 0}, {Ascii::at(18, 2), true, 0}});
    }
    m.set_stairs(a_foot, a_top, b_top, b_foot);
    m.set_home(homes[i]);
    m.set_targets(targets[i]);
    std::vector<int> theirs;
    for (int j = 0; j < n; ++j) {
      if (j != i) theirs.insert(theirs.end(), targets[j].begin(), targets[j].end());
    }
    if (with_peers) m.set_peer_floors(theirs);
    robots.push_back({homes[i], 0.0});
  }
  const double dt = 0.02;
  std::vector<Output> out(n), prev(n);
  std::vector<bool> started(n, false), over(n, false);
  TeamResult res;
  auto peer_of = [&](int j, const Output& o) {
    Peer p;
    p.id = j;
    p.x = robots[j].pos.x;
    p.y = robots[j].pos.y;
    p.z = 2.7 * (std::max(missions[j].floor(), 1) - 1);
    p.claim_lo = o.claim_lo;
    p.claim_hi = o.claim_hi;
    p.claim_dir = o.claim_dir;
    p.claim_stop = o.claim_stop;
    return p;
  };
  for (int step = 0; step < 150000; ++step) {
    const double t = step * dt;
    prev = out;
    for (int i = 0; i < n; ++i) {
      if (targets[i].empty()) {
        over[i] = true;
        continue;
      }
      if (!started[i]) {
        if (t < i * start_gap) continue;
        missions[i].start(1, robots[i].pos, t);
        started[i] = true;
      }
      if (over[i]) continue;
      Mission& m = missions[i];
      Robot& r = robots[i];
      std::vector<Peer> peers;
      for (int j = 0; j < n && with_peers; ++j) {
        if (j != i) peers.push_back(peer_of(j, stale ? prev[j] : out[j]));
      }
      Input in;
      in.time = t;
      in.x = r.pos.x;
      in.y = r.pos.y;
      in.z = 2.7 * (m.floor() - 1);
      in.yaw = r.yaw;
      in.peers = peers.data();
      in.n_peers = static_cast<int>(peers.size());
      std::vector<Detection> det;
      in.det_fresh = step % 5 == 0;
      if (in.det_fresh) {
        const GridMap* map = m.map(m.floor());
        for (const FakeFire& f : fires) {
          const Vec2 d = f.pos - r.pos;
          if (f.floor == m.floor() && f.hp > 0.0 && norm(d) < 6.0 &&
              std::fabs(wrap(std::atan2(d.y, d.x) - r.yaw)) < 0.9 && map->sight(r.pos, f.pos)) {
            det.push_back({Kind::Fire, f.pos.x, f.pos.y, 0.4, 0.5});
          }
        }
      }
      in.det = det.data();
      in.n_det = static_cast<int>(det.size());
      out[i] = m.step(in);
      r.move(out[i].cmd, dt);
      res.retreat_ticks += m.retreating() ? 1 : 0;
      if (out[i].spray) {
        for (FakeFire& f : fires) {
          const Vec2 d = f.pos - r.pos;
          if (f.floor == m.floor() && norm(d) < 4.0 && std::fabs(wrap(std::atan2(d.y, d.x) - (r.yaw + out[i].pan))) < 0.2) {
            f.hp -= dt;
          }
        }
      }
      if (trace && (out[i].claim_lo != prev[i].claim_lo || out[i].claim_hi != prev[i].claim_hi ||
                    out[i].claim_dir != prev[i].claim_dir || out[i].state != prev[i].state)) {
        std::printf("    %7.2f r%d state %d floor %d claim [%d,%d] dir %+d stop %d at (%.2f, %.2f)\n", t, i,
                    static_cast<int>(out[i].state), out[i].floor, out[i].claim_lo, out[i].claim_hi, out[i].claim_dir,
                    out[i].claim_stop, r.pos.x, r.pos.y);
      }
      Event e;
      while (m.poll_event(e)) {
        if (trace) {
          std::printf("    %7.2f r%d event %d floor %d id %d at (%.2f, %.2f)\n", t, i, static_cast<int>(e.type), e.floor,
                      e.id, e.x, e.y);
        }
        switch (e.type) {
          case EventType::Yield: ++res.yields; break;
          case EventType::FireOut:
            ++res.fires_out;
            for (int j = 0; j < n && with_peers; ++j) {              // 껐다고 다른 로봇에게 알린다
              if (j != i) missions[j].note_fire_out(e.floor, {e.x, e.y}, 0.5);
            }
            break;
          case EventType::Failed:
          case EventType::FireGiveUp:
          case EventType::ViewpointSkipped:
          case EventType::Stuck: ++res.bad; break;
          default: break;
        }
      }
      if (out[i].state == State::Done || out[i].state == State::Failed) {
        over[i] = true;
        res.finish[i] = t;
      }
    }
    if (n == 2 && with_peers) {
      const Output& p = out[0];
      const Output& q = out[1];
      const bool both = p.claim_lo > 0 && q.claim_lo > 0;
      const bool overlap = both && p.claim_lo <= q.claim_hi && q.claim_lo <= p.claim_hi;
      const bool p_stairs = p.claim_lo != p.claim_hi, q_stairs = q.claim_lo != q.claim_hi;
      if (overlap) ++res.overlap_ticks;
      if (overlap && (p_stairs || q_stairs)) ++res.stair_clash;                 // 한 대가 계단에 있는데 겹쳤다
      if (both && p_stairs && q_stairs && p.claim_dir == -q.claim_dir) {
        // 둘 다 계단 위에서 서로를 향해 간다
        const int pa = p.claim_dir < 0 ? p.claim_stop : p.claim_lo, pb = p.claim_dir > 0 ? p.claim_stop : p.claim_hi;
        const int qa = q.claim_dir < 0 ? q.claim_stop : q.claim_lo, qb = q.claim_dir > 0 ? q.claim_stop : q.claim_hi;
        if (pa <= qb && qa <= pb) ++res.stair_clash;
      }
      if (started[0] && started[1] && !p_stairs && !q_stairs && missions[0].floor() == missions[1].floor()) {
        const double gap = dist(robots[0].pos, robots[1].pos);
        res.min_gap = std::min(res.min_gap, gap);
        if (gap < 0.45) ++res.close_ticks;
      }
    }
    if (std::all_of(over.begin(), over.end(), [](bool b) { return b; })) {
      res.time = t;
      break;
    }
  }
  res.done = true;
  for (int i = 0; i < n; ++i) {
    if (targets[i].empty()) continue;
    res.done = res.done && out[i].state == State::Done && dist(robots[i].pos, homes[i]) < 0.5 && missions[i].floor() == 1;
  }
  return res;
}

static void test_team() {
  std::printf("team\n");
  // 층 나누기: 가장 늦게 끝나는 쪽이 가장 빠르게, 가장 높은 층은 0번
  CHECK((assign_floors({6, 8}, 2) == std::vector<int>{1, 0}));
  CHECK((assign_floors({2, 3, 4}, 2) == std::vector<int>{1, 1, 0}));
  CHECK((assign_floors({6, 8, 9}, 2) == std::vector<int>{1, 1, 0}));
  CHECK((assign_floors({9, 2, 7}, 2) == std::vector<int>{0, 1, 1}));
  CHECK((assign_floors({5}, 2) == std::vector<int>{0}));
  CHECK(assign_floors({}, 2).empty());
  CHECK((assign_floors({3, 7}, 1) == std::vector<int>{0, 0}));
  CHECK((assign_floors({2, 5, 9}, 3) == std::vector<int>{2, 1, 0}));
  // 가는 길 앞의 장애물까지의 거리: 뒤에 있는 것은 세지 않는다
  {
    PathFollower f;
    f.set_path({{0, 0}, {4, 0}, {4, 4}}, FollowParams());
    f.update({0.5, 0.0}, 0.0);
    CHECK(std::fabs(f.clearance_ahead({0.5, 0}, {1.2, 0.3}, 1.2) - 0.3) < 1e-6);
    CHECK(f.clearance_ahead({0.5, 0}, {0.1, 0.0}, 1.2) > 100.0);              // 뒤
    CHECK(f.clearance_ahead({0.5, 0}, {2.5, 0.0}, 1.2) > 0.75);               // 1.2 m 보다 멀다
    CHECK(f.clearance_ahead({3.5, 0}, {4.0, 0.6}, 1.2) < 0.1);                // 모퉁이 너머
  }
  // 불은 층마다 하나, 끄는 데 걸리는 시간을 바꿔 가며 두 로봇이 계단에서 만나는 때를 여러 가지로 만든다
  struct Case {
    std::vector<std::vector<int>> targets;
    const char* name;
  };
  const std::vector<Case> cases = {
      {{{5}, {2, 3}}, "나눈 대로"},
      {{{4, 6}, {2, 5}}, "층이 엇갈림"},
      {{{3, 6}, {4}}, "사이에 낀 층"},
      {{{2, 6}, {3, 5}}, "번갈아"},
  };
  const double hps[] = {3.0, 14.0, 27.0, 41.0};
  int runs = 0, yields = 0;
  double single = 0.0, team = 0.0;
  for (const Case& c : cases) {
    for (double h0 : hps) {
      for (double h1 : hps) {
        for (int stale = 0; stale < 2; ++stale) {
          std::vector<FakeFire> fires;
          for (int r = 0; r < 2; ++r) {
            for (int f : c.targets[r]) fires.push_back({f, f % 2 ? Ascii::at(14, 2) : Ascii::at(8, 9), r == 0 ? h0 : h1});
          }
          const TeamResult res = run_team(c.targets, fires, stale != 0, 3.0);
          ++runs;
          yields += res.yields;
          const bool ok = res.done && res.bad == 0 && res.fires_out == static_cast<int>(fires.size()) &&
                          res.stair_clash == 0 && res.close_ticks == 0 && res.overlap_ticks <= (stale ? 3 : 0);
          if (!ok) {
            std::printf("  %s hp %.0f/%.0f stale %d: done %d bad %d out %d/%zu overlap %d clash %d close %d gap %.2f t %.0f\n",
                        c.name, h0, h1, stale, res.done, res.bad, res.fires_out, fires.size(), res.overlap_ticks,
                        res.stair_clash, res.close_ticks, res.min_gap, res.time);
          }
          CHECK(ok);
          if (&c == &cases[0] && h0 == 14.0 && h1 == 14.0 && stale == 0) {
            team = res.time;
            // 같은 일을 한 대가 다 하면
            single = run_team({{2, 3, 5}}, fires, false, 0.0).time;
          }
        }
      }
    }
  }
  std::printf("  %d runs, %d yields, one robot %.0f s, two robots %.0f s\n", runs, yields, single, team);
  CHECK(yields > 0);                       // 기다린 적이 있어야 규칙을 시험한 것이다
  CHECK(team < 0.8 * single);
  // 계단 앞 구역을 아주 크게 잡으면 수색을 마친 자리가 구역 안이다. 그때 마주 오는 로봇이 있으면 구역 밖으로 물러난다
  int retreats = 0;
  for (double h0 : hps) {
    for (double h1 : hps) {
      for (int stale = 0; stale < 2; ++stale) {
        // 0번이 2층을 오래 수색하는 동안 1번은 3층을 마치고 내려온다: 0번이 6층으로 올라가려 할 때 마주친다
        const std::vector<std::vector<int>> targets = {{2, 6}, {3}};
        std::vector<FakeFire> fires;
        for (int r = 0; r < 2; ++r) {
          for (int f : targets[r]) fires.push_back({f, f % 2 ? Ascii::at(14, 2) : Ascii::at(8, 9), r == 0 ? h0 : h1});
        }
        const TeamResult res = run_team(targets, fires, stale != 0, 3.0, true, false, 3.6);
        retreats += res.retreat_ticks;
        const bool ok = res.done && res.bad == 0 && res.fires_out == 3 && res.stair_clash == 0 && res.close_ticks == 0 &&
                        res.overlap_ticks <= (stale ? 3 : 0);
        if (!ok) {
          std::printf("  큰 구역 hp %.0f/%.0f stale %d: done %d bad %d out %d overlap %d clash %d close %d gap %.2f t %.0f\n",
                      h0, h1, stale, res.done, res.bad, res.fires_out, res.overlap_ticks, res.stair_clash,
                      res.close_ticks, res.min_gap, res.time);
        }
        CHECK(ok);
      }
    }
  }
  std::printf("  big zone: %d ticks spent stepping aside\n", retreats);
  CHECK(retreats > 0);
  // 다른 로봇을 알려 주지 않으면 계단에서 겹친다 (이 시험이 겹침을 잡아낸다는 확인)
  {
    std::vector<FakeFire> fires = {{4, Ascii::at(8, 9), 3.0}, {6, Ascii::at(8, 9), 3.0}, {2, Ascii::at(8, 9), 3.0},
                                   {5, Ascii::at(14, 2), 3.0}};
    const TeamResult blind = run_team({{4, 6}, {2, 5}}, fires, false, 3.0, false);
    CHECK(blind.done);
  }
}

// --- 걸어 다니는 사람 ----------------------------------------------------------------
//
// 가짜 사람: a 와 b 사이를 오간다 (같으면 서 있는다). 사람도 로봇을 본다: 가는 쪽 1 m 안에 로봇이 있으면 선다.
// leave 를 주면 그때까지 a 에 서 있다가 b 로 가서 머문다.
struct FakeWalker {
  int id;
  Vec2 a, b;
  double leave;
  double speed = 1.0;
  int floor = 1;
  Vec2 pos, vel;
  int dir = 1;
  FakeWalker(int id_, Vec2 a_, Vec2 b_, double leave_ = -1.0) : id(id_), a(a_), b(b_), leave(leave_), pos(a_) {}
  void step(Vec2 robot, bool robot_here, double t, double dt) {
    vel = {0.0, 0.0};
    if (t < leave) return;
    const Vec2 d = (dir > 0 ? b : a) - pos;
    if (norm(d) < 0.05) {
      if (leave < 0.0) dir = -dir;
      return;
    }
    const Vec2 u = d * (1.0 / norm(d));
    const Vec2 r = robot - pos;
    if (robot_here && norm(r) < 1.0 && r.x * u.x + r.y * u.y > 0.0) return;
    vel = u * speed;
    pos = pos + vel * dt;
  }
};

struct PeopleResult {
  State end = State::Idle;
  double closest = 1e9;            // 로봇과 사람이 가장 가까웠던 거리
  double waited = 0.0;             // 사람을 기다리며 서 있은 시간
  double zone_enter = -1.0;        // 1층 계단 앞 구역에 처음 들어선 때
  double stairs_start = -1.0;      // 처음 계단에 들어선 때
  int waits = 0, skipped = 0, bad = 0;
  int deferred = 0, gave_up = 0, fires_out = 0;
  std::vector<Object> people;
};

// kTwoRooms 에서 임무를 돌린다. 살필 곳은 왼쪽 방과 오른쪽 방에 하나씩. top 이 2 면 2층만 수색한다.
// stair_person: 이때까지 계단 안에 사람이 보인다 (음수면 없다). hop: 첫 계단에 들어설 때 사람들을 2층으로 옮긴다.
// fire: 1층의 이 자리에 불이 있다 (물을 1.5초 맞으면 꺼진다).
// tracker: 사람 추적기가 있다 (없으면 movers 를 주지 않는다. 감지기가 본 사람만 안다).
static PeopleResult run_people(MissionConfig cfg, int top, std::vector<FakeWalker> walkers, double stair_person = -1.0,
                               bool hop = false, const Vec2* fire = nullptr, bool tracker = true) {
  const Ascii a(kTwoRooms);
  cfg.floors = cfg.top_floor = top;
  cfg.return_home = false;
  Mission mission(cfg);
  for (int f = 1; f <= top; ++f) {
    mission.set_floor_map(f, a.map());
    mission.set_viewpoints(f, {{Ascii::at(3, 8), true, 0}, {Ascii::at(18, 2), true, 0}});
  }
  const Vec2 a_foot = Ascii::at(20, 8), a_top = Ascii::at(21.5, 8), b_top = Ascii::at(21.5, 9.5),
             b_foot = Ascii::at(20, 9.5);
  mission.set_stairs(a_foot, a_top, b_top, b_foot);
  mission.set_stair_zone(Ascii::at(20.8, 7.0), Ascii::at(22.5, 10.4));
  const Vec2 home = Ascii::at(1.5, 1.5), front = (a_foot + b_foot) * 0.5;
  mission.set_home(home);
  mission.set_targets({top});
  Robot robot{home, 0.0};
  mission.start(1, robot.pos, 0.0);

  PeopleResult res;
  const double dt = 0.02, H = 2.7;
  double fire_hp = 1.5;
  Output out;
  for (int step = 0; step < 60000; ++step) {
    const double t = step * dt;
    const int floor = mission.floor();
    const GridMap* map = mission.map(floor);
    for (FakeWalker& w : walkers) w.step(robot.pos, w.floor == floor, t, dt);
    Input in;
    in.time = t;
    in.x = robot.pos.x;
    in.y = robot.pos.y;
    in.z = 0.3 + H * (floor - 1);
    in.yaw = robot.yaw;
    std::vector<Mover> movers;
    std::vector<Detection> det;
    in.det_fresh = step % 5 == 0;
    for (const FakeWalker& w : walkers) {
      if (w.floor != floor || !map->sight(robot.pos, w.pos)) continue;
      const Vec2 d = w.pos - robot.pos;
      res.closest = std::min(res.closest, norm(d));
      if (tracker && norm(d) < 7.0) movers.push_back({w.id, w.pos.x, w.pos.y, H * (floor - 1), w.vel.x, w.vel.y});
      if (in.det_fresh && norm(d) < 6.0 && std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9) {
        det.push_back({Kind::Person, w.pos.x, w.pos.y, 0.3, 0.35, w.id, true});
      }
    }
    if (t < stair_person) movers.push_back({99, a_top.x, a_top.y, H * (floor - 1) + 0.9, 0.0, 0.0});
    if (fire != nullptr && fire_hp > 0.0 && floor == 1 && in.det_fresh) {
      const Vec2 d = *fire - robot.pos;
      if (norm(d) < 6.0 && std::fabs(wrap(std::atan2(d.y, d.x) - robot.yaw)) < 0.9 && map->sight(robot.pos, *fire)) {
        det.push_back({Kind::Fire, fire->x, fire->y, 0.4, 0.5});
      }
    }
    in.movers = movers.data();
    in.n_movers = static_cast<int>(movers.size());
    in.tracking = tracker;
    in.det = det.data();
    in.n_det = static_cast<int>(det.size());
    out = mission.step(in);
    robot.move(out.cmd, dt);
    if (out.spray && fire != nullptr && floor == 1) {
      const Vec2 d = *fire - robot.pos;
      if (norm(d) < 4.0 && std::fabs(wrap(std::atan2(d.y, d.x) - (robot.yaw + out.pan))) < 0.2) fire_hp -= dt;
    }
    if (out.waiting_person) res.waited += dt;
    if (res.zone_enter < 0.0 && floor == 1 && dist(robot.pos, front) < cfg.front_radius) res.zone_enter = t;
    Event e;
    while (mission.poll_event(e)) {
      switch (e.type) {
        case EventType::PersonWait: ++res.waits; break;
        case EventType::ViewpointSkipped: ++res.skipped; break;
        case EventType::FireDeferred: ++res.deferred; break;
        case EventType::FireGiveUp: ++res.gave_up; break;
        case EventType::FireOut: ++res.fires_out; break;
        case EventType::StairsStart:
          if (res.stairs_start < 0.0) {
            res.stairs_start = t;
            if (hop) {
              for (FakeWalker& w : walkers) {
                w.floor = 2;
                w.pos = w.a = w.b = Ascii::at(14, 8);
              }
            }
          }
          break;
        case EventType::Failed:
        case EventType::Stuck: ++res.bad; break;
        default: break;
      }
    }
    if (out.state == State::Done || out.state == State::Failed) break;
  }
  res.end = out.state;
  for (const Object& o : mission.objects()) {
    if (o.kind == Kind::Person) res.people.push_back(o);
  }
  return res;
}

static void test_people() {
  std::printf("people\n");
  MissionConfig cfg;
  // 오른쪽 방에서 로봇이 갈 길을 가로질러 오가는 사람: 그 앞에서 서거나 돌아가고, 닿지 않는다
  {
    const PeopleResult r = run_people(cfg, 1, {{1, Ascii::at(14, 1), Ascii::at(14, 9)}});
    CHECK(r.end == State::Done);
    CHECK(r.closest > 0.6);
    CHECK(r.skipped == 0 && r.bad == 0);
    CHECK(r.people.size() == 1 && r.people[0].upright && r.people[0].moving && r.people[0].track == 1);
  }
  // 갈 길 바로 옆에 서 있는 사람: 오래 서 있지 않고 돌아서 간다. 서 있는 사람에게는 지도에 금지 구역을 두지 않는다
  {
    const PeopleResult r = run_people(cfg, 1, {{2, Ascii::at(14, 3), Ascii::at(14, 3)}});
    CHECK(r.end == State::Done);
    CHECK(r.closest > 0.7);
    CHECK(r.waited < 3.0);
    CHECK(r.skipped == 0 && r.bad == 0);
    CHECK(r.people.size() == 1 && r.people[0].upright && !r.people[0].moving && r.people[0].keepout < 0);
  }
  // 사람 추적기가 없으면 (감지기만 있으면) 서 있는 사람도 지도에 금지 구역으로 두고 돌아간다
  {
    const PeopleResult r = run_people(cfg, 1, {{2, Ascii::at(14, 3), Ascii::at(14, 3)}}, -1.0, false, nullptr, false);
    CHECK(r.end == State::Done);
    CHECK(r.closest > 0.6);
    CHECK(r.waits == 0 && r.skipped == 0 && r.bad == 0);
    CHECK(r.people.size() == 1 && r.people[0].upright && r.people[0].keepout >= 0);
  }
  // 하나뿐인 문을 40초 동안 막고 서 있는 사람: 그 앞에서 기다리다가 문 너머의 살필 곳을 건너뛴다.
  // (수색을 마치면 계단 앞으로 가는데 그 길도 이 문이다. 사람이 비킨 뒤에 지나가서 임무를 마친다)
  {
    const PeopleResult r = run_people(cfg, 1, {{3, Ascii::at(11, 5.5), Ascii::at(14, 9), 40.0}});
    CHECK(r.end == State::Done);
    CHECK(r.closest > 0.7);
    CHECK(r.skipped == 1 && r.waits >= 1 && r.bad == 0);
    CHECK(r.waited > cfg.person_timeout - 2.0);
  }
  // 문 너머 방에 불이 있는데 문간에 사람이 서 있다: 그 불을 포기하지 않고 미뤄 둔다. 사람이 비키면 (50초) 들어가서
  // 살필 곳을 보고, 미뤘던 불도 끈다
  {
    const Vec2 fire = Ascii::at(16, 6);
    const PeopleResult r = run_people(cfg, 1, {{5, Ascii::at(11, 5.5), Ascii::at(14, 1), 50.0}}, -1.0, false, &fire);
    CHECK(r.end == State::Done && r.bad == 0);
    CHECK(r.deferred == 1 && r.gave_up == 0 && r.fires_out == 1 && r.skipped == 0);
    CHECK(r.closest > 0.7);
  }
  // 사람이 끝내 비키지 않으면 (400초) 세 번 미뤘다가 포기한다. 영영 기다리지는 않는다
  {
    const Vec2 fire = Ascii::at(16, 6);
    const PeopleResult r = run_people(cfg, 1, {{6, Ascii::at(11, 5.5), Ascii::at(14, 1), 400.0}}, -1.0, false, &fire);
    CHECK(r.end == State::Done && r.bad == 0);
    CHECK(r.deferred == cfg.person_retries && r.gave_up == 1 && r.fires_out == 0);
  }
  // 계단: 계단 앞 구역에 들어서면 정해진 시간만큼 머문 뒤에 계단으로 간다 (그동안 계단 안의 사람이 다 나온다)
  cfg.stair_hold_up = 6.0;
  const PeopleResult free = run_people(cfg, 2, {{4, Ascii::at(5, 3), Ascii::at(5, 3)}}, -1.0, true);
  CHECK(free.end == State::Done && free.bad == 0);
  CHECK(free.zone_enter > 0.0 && free.stairs_start - free.zone_enter >= cfg.stair_hold_up);
  CHECK(free.stairs_start - free.zone_enter < cfg.stair_hold_up + 12.0);
  CHECK(free.waited > cfg.stair_hold_up - 1.0 && free.waits >= 1);
  // 1층에서 본 사람을 2층에서 다시 보면 같은 사람이다 (추적 번호). 걸어 다니는 사람으로 적고, 마지막으로 본 층을 적는다
  CHECK(free.people.size() == 1 && free.people[0].moving && free.people[0].floor == 2 && free.people[0].track == 4);
  // 머물 시간이 지났어도 계단 안에 사람이 보이면 들어서지 않는다. 안 보이게 되고 stair_clear 가 지나야 올라간다
  {
    const double until = free.stairs_start + 15.0;
    const PeopleResult r = run_people(cfg, 2, {}, until);
    CHECK(r.end == State::Done && r.bad == 0);
    CHECK(r.stairs_start >= until + cfg.stair_clear - 0.05 && r.stairs_start < until + cfg.stair_clear + 2.0);
  }
}

int main(int argc, char** argv) {
  if (argc == 6) {                         // 두 대 시험 한 가지를 풀어서 본다: 0번의 층들, 1번의 층들, hp0, hp1, stale
    auto parse = [](const char* s) {
      std::vector<int> v;
      for (const char* c = s; *c != 0; ++c) {
        if (*c >= '1' && *c <= '9') v.push_back(*c - '0');
      }
      return v;
    };
    const std::vector<std::vector<int>> targets = {parse(argv[1]), parse(argv[2])};
    std::vector<FakeFire> fires;
    for (int r = 0; r < 2; ++r) {
      for (int f : targets[r]) fires.push_back({f, f % 2 ? Ascii::at(14, 2) : Ascii::at(8, 9), std::atof(argv[3 + r])});
    }
    const TeamResult res = run_team(targets, fires, std::atoi(argv[5]) != 0, 3.0, true, true,
                                    std::getenv("HD_FRONT") != nullptr ? std::atof(std::getenv("HD_FRONT")) : 1.2);
    std::printf("done %d bad %d out %d overlap %d clash %d close %d gap %.2f t %.0f\n", res.done, res.bad,
                res.fires_out, res.overlap_ticks, res.stair_clash, res.close_ticks, res.min_gap, res.time);
    return 0;
  }
  test_grid();
  test_planner();
  test_follower();
  test_mission();
  test_mission_targets();
  test_team();
  test_people();
  test_merge_fires();
  test_restand();
  test_stairs_stall();
  test_fall_and_aim();
  test_water();
  test_scout();
  if (g_failed != 0) {
    std::printf("%d check(s) failed\n", g_failed);
    return 1;
  }
  std::printf("all tests passed\n");
  return 0;
}
