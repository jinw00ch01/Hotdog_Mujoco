// 임무 상태기계: 층마다 돌아다니며 수색하고, 불을 찾으면 다가가서 끄고, 다음 층으로 올라간다.
//
//   Idle → Search ⇄ Scan            한 층의 살필 곳(viewpoint)을 차례로 찾아가 제자리에서 한 바퀴 돌며 본다
//            │  ▲
//            ▼  │ (불이 꺼짐 / 포기)
//         Approach → Extinguish      불을 보면 떨어져 설 자리로 가서 물대포를 겨누고 쏜다
//            │
//            ▼ (그 층을 다 봄)
//          Stairs → (윗층) Search    계단 앞으로 가서 계단을 올려다보고(불이 있으면 그 자리에서 끈다) 한 층 올라간다
//            │
//            ▼ (갈 층을 다 봄)
//          Return → Done             계단으로 1층까지 내려와 출입구 밖으로 나간다
//
// 갈 층(set_targets)을 정해 주면 그 층들만 수색하고 나머지 층은 계단만 지나간다. 정하지 않으면 시작한 층부터
// top_floor 까지 모두 수색한다.
// 걷다가 한자리에 묶이면 Recover (뒤로 물러났다가 길을 다시 찾는다), 넘어지면 Failed.
//
// 이 클래스는 시뮬레이터를 모른다. 매 틱 로봇의 자세와 인식 결과(Detection)를 받고 속도 명령과 물대포 명령을 낸다.
#pragma once

#include <deque>
#include <map>
#include <vector>

#include "hotdog/follower.hpp"
#include "hotdog/grid_map.hpp"
#include "hotdog/planner.hpp"
#include "hotdog/types.hpp"

namespace hotdog {

enum class State : int {
  Idle = 0, Search = 1, Scan = 2, Approach = 3, Extinguish = 4, Stairs = 5, Return = 6, Done = 7, Failed = 8,
  Recover = 9,
};

enum class Kind : int { Fire = 0, Smoke = 1, Person = 2 };

enum class Status : int { Active = 0, Extinguished = 1, GaveUp = 2 };

enum class EventType : int {
  MissionStart = 0, FloorStart = 1, FireFound = 2, SmokeFound = 3, PersonFound = 4, ExtinguishStart = 5,
  FireOut = 6, FireGiveUp = 7, Reignite = 8, ViewpointSkipped = 9, FloorDone = 10, StairsStart = 11,
  StairsDone = 12, ReturnStart = 13, MissionDone = 14, Fell = 15, Stuck = 16, Failed = 17,
  StairsStall = 18,
  FireMerged = 19,                 // 둘로 센 불이 같은 불이었다 (id 는 없어진 쪽의 번호)
};

struct MissionConfig {
  int floors = 10;
  int top_floor = 10;              // 이 층까지 수색한다
  bool return_home = true;         // 다 끝나면 1층 출입구 밖으로 돌아온다
  double walk_speed = 0.7;         // m/s
  double stair_speed = 0.7;        // m/s. 0.6 아래에서는 예전 보행 정책이 계단 첫 단에서 서 버렸다
  double turn_rate = 1.0;          // 제자리에서 둘러볼 때의 회전 속도 (rad/s)
  double robot_radius = 0.30;      // m
  double standoff = 2.2;           // 불에서 이만큼 떨어져 선다 (m)
  double fire_margin = 0.25;       // 불 크기에 더하는 접근 금지 여유 (m)
  double person_margin = 0.15;     // 사람 크기에 더하는 접근 금지 여유 (m)
  double scan_angle = 2.0 * kPi;   // 살필 곳에서 도는 각도 (rad)
  double acquire_time = 4.0;       // 설 자리에서 이 시간 안에 불이 안 보이면 자리를 옮긴다 (s)
  double fire_gone_time = 1.5;     // 겨누고 있는데 이 시간 동안 불이 안 보이면 꺼진 것으로 본다 (s)
  double extinguish_timeout = 45.0;
  double stairs_timeout = 60.0;    // 한 층 오르내리는 데 주는 시간 (s)
  double stuck_time = 4.0;         // 움직이라는 명령에도 이 시간 동안 제자리면 묶인 것으로 본다 (s)
  double nozzle_height = 0.13;     // 몸통 중심에서 포신 축까지의 높이 (m)
  double cannon_forward = 0.12;    // 몸통 중심에서 포탑 축까지 앞으로 (m)
  double barrel_length = 0.17;     // 포탑 축에서 노즐 끝까지 (m)
  double water_speed = 8.5;        // 물이 노즐을 떠나는 속도 (m/s). 포물선으로 겨눈다. 0 이면 곧게 겨눈다
  int stair_look_frames = 3;       // 계단을 올려다보며 받을 인식 결과의 수. 이만큼 보고 불이 없으면 올라간다
  double stair_look_time = 8.0;    // 올려다보는 시간의 한도 (s). 인식 결과가 안 와도 이 뒤에는 올라간다
  double fall_up_z = 0.3;          // 몸통 위쪽 축의 z 성분이 이보다 작으면 넘어진 것
};

struct Detection {
  Kind kind = Kind::Fire;
  double x = 0.0, y = 0.0, z = 0.0;   // 세계 좌표 (m)
  double size = 0.0;                   // 바닥에서 차지하는 반지름 (m)
};

struct Object {
  int id = 0;
  Kind kind = Kind::Fire;
  int floor = 1;
  Status status = Status::Active;
  Vec2 pos;
  double z = 0.0, size = 0.0;
  double first_seen = 0.0, last_seen = 0.0;
  bool stairs = false;     // 비상계단 안에 있다 (계단 앞에서 올려다보고 찾은 것)
  // 아래는 안에서만 쓴다
  int hits = 0, reseen = 0, tries = 0, keepout = -1;
  Vec2 keepout_pos;
  double keepout_size = 0.0;
};

struct Event {
  EventType type = EventType::MissionStart;
  int floor = 0;
  int id = 0;              // 물체 번호 또는 살필 곳 번호 (없으면 0)
  double x = 0.0, y = 0.0, time = 0.0;
};

struct Viewpoint {
  Vec2 pos;
  bool scan = true;        // 닿으면 제자리에서 한 바퀴 돈다
  int state = 0;           // 0 아직, 1 다녀옴, 2 건너뜀
};

struct Input {
  double time = 0.0;                   // s
  double x = 0.0, y = 0.0, z = 0.0;    // 몸통 중심 (m)
  double yaw = 0.0;
  double up_z = 1.0;                   // 몸통 위쪽 축의 z 성분 (똑바로 서면 1)
  const Detection* det = nullptr;      // 이번 인식 결과
  int n_det = 0;
  bool det_fresh = false;              // 이번 틱에 새 인식 결과가 들어왔는가 (비어 있어도 새 결과다)
};

struct Output {
  Command cmd;
  double pan = 0.0, tilt = 0.0;        // 물대포 관절 목표 (rad). tilt 는 아래쪽이 +
  bool spray = false;
  State state = State::Idle;
  int floor = 1;
  int target = -1;                     // 지금 끄려는 불의 번호
  Vec2 goal;
  int viewpoints_done = 0, viewpoints_total = 0;
};

class HOTDOG_API Mission {
 public:
  explicit Mission(const MissionConfig& cfg = MissionConfig());

  // 준비: 층 지도, 살필 곳, 계단 점(오르는 쪽 입구/계단참, 내려오는 쪽 계단참/입구), 돌아올 곳.
  void set_floor_map(int floor, GridMap map);
  void set_viewpoints(int floor, const std::vector<Viewpoint>& points);
  void set_stairs(Vec2 a_foot, Vec2 a_top, Vec2 b_top, Vec2 b_foot);
  // 계단실이 차지하는 네모 (층 지도에서는 막힌 곳이다). 이 안에서 보인 불 · 연기는 계단의 것으로 다룬다.
  void set_stair_zone(Vec2 lo, Vec2 hi);
  void set_home(Vec2 home) { home_ = home; }
  // 수색할 층들 (드론이 찾은 화재 층). 비우면 시작한 층부터 top_floor 까지 모두. start 전에 부른다.
  void set_targets(std::vector<int> floors);
  const std::vector<int>& targets() const { return targets_; }

  void start(int floor, Vec2 pos, double time);
  void set_paused(bool paused);
  Output step(const Input& in);

  State state() const { return state_; }
  int floor() const { return floor_; }
  const MissionConfig& config() const { return cfg_; }
  const std::vector<Object>& objects() const { return objects_; }
  const std::vector<Vec2>& path() const { return follower_.path(); }
  const GridMap* map(int floor) const;
  // 그 층의 살필 곳을 방문 순서대로 (아직 순서를 정하지 않은 층은 넣은 순서대로).
  std::vector<Viewpoint> viewpoints(int floor) const;
  bool poll_event(Event& out);

  // 물대포 기울기 (아래쪽이 +): 수평 거리 d, 노즐에서 본 표적 높이 dz.
  static double aim_tilt(double d, double dz, double water_speed);

 private:
  struct FloorData {
    GridMap map;
    std::vector<Viewpoint> vps;
    std::vector<int> order;
    bool ordered = false;
    bool done_emitted = false;
  };
  enum Phase { kNavFoot = 0, kOnStairs = 1, kNavHome = 2, kStairLook = 3 };

  void emit(EventType type, int floor, int id = 0, Vec2 at = {});
  void absorb(const Input& in);
  Object* associate(const Detection& d);
  void merge_fires(int id);
  Object* find(int id);
  Object* pick_fire();
  Object* pick_stair_fire();
  bool in_stair_zone(Vec2 p) const;
  bool is_target(int floor) const;
  int last_target() const;
  void begin_stair_look();
  void leave_floor();
  void set_keepout(Object& o);
  void clear_keepout(Object& o);

  bool go_to(Vec2 goal, double reach);
  void enter_floor();
  void finish_floor();
  void begin_scan();
  void begin_approach(Object& fire);
  bool pick_standoff(const Object& fire, Vec2& out) const;
  void begin_extinguish(Object& fire);
  void fire_out(Object& fire);
  void give_up(Object& fire);
  void begin_return();
  void begin_recover();
  void fail();
  bool on_stairs() const;
  bool stalled(const Command& cmd);
  void check_stuck(const Command& cmd);
  Command stairs_command();
  void skip_viewpoint();

  Command do_search();
  Command do_scan();
  Command do_approach();
  Command do_extinguish(const Input& in, Output& out);
  Command do_stairs();
  Command do_return();
  Command do_recover();

  MissionConfig cfg_;
  PlanParams plan_;
  std::map<int, FloorData> floors_;
  Vec2 a_foot_, a_top_, b_top_, b_foot_, home_;
  Vec2 zone_lo_, zone_hi_;
  bool have_zone_ = false;
  std::vector<int> targets_;       // set_targets 로 받은 것
  std::vector<int> plan_floors_;   // 이번 임무에서 수색할 층 (오름차순)

  State state_ = State::Idle;
  State resume_ = State::Idle;
  int floor_ = 1;
  bool paused_ = false;
  double now_ = 0.0, yaw_ = 0.0, z_ = 0.0;
  Vec2 pos_;

  PathFollower follower_;
  bool have_goal_ = false, replan_ = false;
  Vec2 goal_;
  int vp_ = -1;
  int phase_ = kNavFoot;
  int stairs_from_ = 1;
  double stairs_t0_ = 0.0;
  int look_frames_ = 0;
  double look_t0_ = 0.0;

  std::vector<Object> objects_;
  int next_id_ = 1;
  int target_ = -1;
  bool avoid_ = false;
  Vec2 avoid_pos_;

  double scan_accum_ = 0.0, scan_prev_yaw_ = 0.0, scan_t0_ = 0.0;
  double ext_t0_ = 0.0;
  bool ext_seen_ = false;
  bool ext_stairs_ = false;        // 지금 끄는 불이 계단의 불인가 (끝나면 계단 올려다보기로 돌아간다)
  int ext_missing_ = 0;

  Vec2 stuck_pos_;
  double stuck_yaw_ = 0.0, stuck_t0_ = 0.0, recover_until_ = 0.0;
  double stairs_pause_until_ = 0.0;
  int recover_count_ = 0;

  std::deque<Event> events_;
};

}  // namespace hotdog
