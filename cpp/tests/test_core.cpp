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
}

int main() {
  test_grid();
  test_planner();
  test_follower();
  test_mission();
  test_mission_targets();
  test_merge_fires();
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
