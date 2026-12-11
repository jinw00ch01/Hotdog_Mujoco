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
// 로봇이 여러 대면 저마다 Mission 을 하나씩 갖고, 서로의 자리와 "계단 차지"(Peer)를 주고받는다.
//   계단: 한 층의 계단 앞(두 계단 입구 둘레)과 그 사이 계단은 한 번에 한 대만 쓴다. 차지는 층의 구간 [lo, hi] 로
//         적는다 (lo 층 계단 앞 ~ hi 층 계단 앞). 계단을 타려는 로봇은 방향과 내릴 층도 함께 알린다. 올라가는
//         로봇이 지나갈 층들을 내려가려는 로봇이 지나가야 하면, 나중에 온 쪽이 계단 앞 구역 밖(층 안)에서 기다린다.
//         계단 안에서 마주 서면 둘 다 비켜설 곳이 없기 때문이다. 같은 방향이면 한 층 뒤에서 따라간다.
//   층 안: 길을 찾을 때 다른 로봇의 자리를 피해 가고, 바로 앞에 다른 로봇이 있으면 서서 돌아갈 길을 다시 찾는다.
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
  Yield = 20,                      // 다른 로봇을 기다린다 (id 는 그 로봇의 번호)
  FireOutByPeer = 21,              // 알고 있던 불을 다른 로봇이 껐다고 알려 왔다
  PersonWait = 22,                 // 사람이 지나가기를 기다린다 (id 는 그 사람의 추적 번호. 계단 앞에서 머무는 것이면 0)
  FireDeferred = 23,               // 불로 가는 길을 사람이 막고 서 있어서 그 불을 미뤘다. 다른 곳부터 보고 다시 온다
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
  // 로봇이 여러 대일 때
  int id = 0;                      // 이 로봇의 번호. 서로 비켜야 할 때 번호가 작은 쪽이 먼저 간다
  double front_radius = 2.0;       // 계단 앞 구역: 두 계단 입구의 가운데에서 이 거리 안 (m)
  double peer_ahead = 1.2;         // 가는 길의 이만큼 앞까지 다른 로봇이 있는지 본다 (m)
  double peer_block = 0.6;         // 그 길에서 이 거리 안에 다른 로봇이 있으면 선다 (m)
  double peer_radius = 0.5;        // 길을 찾을 때 다른 로봇을 이 반지름의 원으로 피한다 (m)
  double peer_patience = 4.0;      // 앞의 로봇 때문에 이만큼 서 있었으면 돌아갈 길을 다시 찾는다 (s). 번호가 작은 쪽은 1초
  double peer_timeout = 180.0;     // 계단을 이만큼 기다려도 안 비면 그냥 간다 (s). 상대가 쓰러졌을 때를 위한 것
  // 움직이는 사람이 있을 때 (Input 의 movers 로 지금 보이는 사람들을 받는다)
  double person_radius = 0.6;      // 길을 찾을 때 걷는 사람을 이 반지름의 원으로 피한다 (m)
  double person_still_radius = 0.5;  // 서 있는 사람은 이 반지름으로 (m)
  double person_ahead = 1.6;       // 가는 길의 이만큼 앞까지 사람이 있는지 본다 (m)
  double person_block = 0.9;       // 그 길에서 이 거리 안에 걷는 사람이 있으면 선다 (m)
  double person_still_block = 0.65;  // 서 있는 사람은 이 거리 안에 있을 때 (m). 돌아가는 길이 이보다는 멀리 지나간다
  double person_lead = 0.6;        // 걷는 사람은 이 시간 뒤에 있을 자리도 같이 본다 (s)
  int person_retries = 3;          // 사람이 길을 막은 불은 이만큼까지 미뤘다가 다시 가 본다. 그래도 막혀 있으면 포기한다
  double person_retry = 30.0;      // 미룬 불로 다시 가기까지 두는 시간 (s). 그동안 다른 곳을 본다
  double person_timeout = 25.0;    // 살필 곳으로 가는 길을 사람이 이만큼 막고 있으면 가까이에서 둘러보거나 건너뛴다 (s).
                                   // 불로 다가가는 길은 이 두 배를 기다리고 그 불을 포기한다
  // 계단은 폭이 좁아 사람과 비켜 갈 수 없다. 사람은 로봇이 계단 앞에 오면 새로 들어서지 않으므로 (world/crowd.py),
  // 로봇은 이미 들어선 사람이 다 빠져나올 시간만큼 계단 앞 구역의 어귀에서 머문 뒤에 계단 입구로 간다.
  double stair_hold_up = 0.0;      // 올라가려고 층에서 계단 앞으로 왔을 때 머무는 시간 (s). 0 이면 머물지 않는다
  double stair_hold_down = 0.0;    // 내려가려고 왔을 때 (올라오는 사람은 더 오래 걸린다)
  double stair_clear = 1.0;        // 계단 안에 사람이 이만큼 안 보여야 계단에 들어선다 (s)
  double stair_gap = 2.2;          // 계단 위에서 가는 쪽 이 거리 안에 사람이 보이면 선다 (m)
};

struct Detection {
  Kind kind = Kind::Fire;
  double x = 0.0, y = 0.0, z = 0.0;   // 세계 좌표 (m)
  double size = 0.0;                   // 바닥에서 차지하는 반지름 (m)
  int track = 0;                       // 사람: 같은 사람이면 같은 번호 (인식기가 붙인다. 모르면 0)
  bool upright = false;                // 사람: 서 있거나 걷는 사람이다 (쓰러진 사람이 아니다)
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
  int track = 0;           // 사람: 추적 번호 (없으면 0)
  bool moving = false;     // 사람: 걸어 다니는 것을 보았다 (걷는 모습을, 또는 다른 자리에서 다시)
  bool upright = false;    // 사람: 서 있거나 걷는 사람이다 (인식기가 그렇게 보았거나 Input 의 movers 에 나왔다). 언제든
                           // 걸어갈 수 있으므로 지도에 금지 구역을 두지 않고 보일 때마다 피한다. pos 와 floor 는 마지막으로 본 곳이다
  // 아래는 안에서만 쓴다
  int hits = 0, reseen = 0, tries = 0, keepout = -1;
  int deferred = 0;        // 불: 사람이 길을 막아 미룬 횟수
  double retry_at = 0.0;   // 불: 미뤘으면 이때부터 다시 끄러 간다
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

// 다른 로봇이 알려 온 것 (그 로봇의 Output 과 자세에서 만든다).
struct Peer {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;    // 몸통 중심 (m)
  int claim_lo = 0, claim_hi = 0;      // 계단 차지: lo 층 계단 앞 ~ hi 층 계단 앞 (없으면 0)
  int claim_dir = 0;                   // +1 올라가는 중, -1 내려가는 중, 0 계단 앞에 있기만 함
  int claim_stop = 0;                  // 그 방향으로 가다가 계단을 벗어날 층 (방향이 0 이면 뜻이 없다)
};

// 지금 보이는 사람 (서 있거나 걷는 사람. 쓰러진 사람은 인식 결과로만 받는다).
struct Mover {
  int id = 0;                          // 추적 번호 (Detection 의 track 과 같은 번호)
  double x = 0.0, y = 0.0, z = 0.0;    // 발 자리 (m)
  double vx = 0.0, vy = 0.0;           // 속도 (m/s)
};

struct Input {
  double time = 0.0;                   // s
  double x = 0.0, y = 0.0, z = 0.0;    // 몸통 중심 (m)
  double yaw = 0.0;
  double up_z = 1.0;                   // 몸통 위쪽 축의 z 성분 (똑바로 서면 1)
  const Detection* det = nullptr;      // 이번 인식 결과
  int n_det = 0;
  bool det_fresh = false;              // 이번 틱에 새 인식 결과가 들어왔는가 (비어 있어도 새 결과다)
  const Peer* peers = nullptr;         // 다른 로봇들 (없으면 혼자 하는 임무와 똑같이 움직인다)
  int n_peers = 0;
  const Mover* movers = nullptr;       // 지금 보이는 사람들 (없으면 사람을 피하는 일은 하지 않는다)
  int n_movers = 0;
  bool tracking = false;               // movers 를 주는 사람 추적기가 있다 (지금 아무도 안 보여도 true). 한 번도 true 가
                                       // 아니었으면 서 있는 사람도 쓰러진 사람처럼 지도에 접근 금지 구역으로 둔다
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
  int claim_lo = 0, claim_hi = 0, claim_dir = 0, claim_stop = 0;   // 이 로봇의 계단 차지 (다른 로봇에게 Peer 로 알린다)
  bool waiting = false;                // 다른 로봇을 기다리느라 서 있다
  bool waiting_person = false;         // 사람이 지나가기를 기다리느라 서 있다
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
  // 다른 로봇이 맡은 층들. 그 층을 지나가다 본 불은 계단 앞을 막는 것(계단 앞 구역 가까이의 불과 계단참의 불)만 끈다.
  void set_peer_floors(std::vector<int> floors) { peer_floors_ = std::move(floors); }
  // 다른 로봇이 (floor, pos) 의 불을 껐다고 알려 왔다. 내가 알던 불이면 꺼진 것으로 적고, 끄러 가던 중이면 그만둔다.
  void note_fire_out(int floor, Vec2 pos, double size);
  const std::vector<int>& targets() const { return targets_; }
  bool retreating() const { return retreat_; }     // 마주 오는 로봇에게 계단 앞을 내주려고 물러나는 중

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
  Object* pick_fire(bool deferred = false);
  void defer(Object& fire);
  Object* pick_stair_fire();
  bool in_stair_zone(Vec2 p) const;
  bool is_target(int floor) const;
  int last_target() const;
  void begin_stair_look();
  void leave_floor();
  void set_keepout(Object& o);
  void clear_keepout(Object& o);

  std::vector<int> add_traffic_discs(GridMap& map, const Vec2* goal);
  bool go_to(Vec2 goal, double reach);
  void enter_floor();
  void finish_floor();
  void begin_scan();
  void begin_approach(Object& fire);
  bool pick_standoff(const Object& fire, Vec2& out);
  bool pick_standoff_in(const GridMap& map, const Object& fire, Vec2& out) const;
  void begin_extinguish(Object& fire);
  void fire_out(Object& fire);
  void give_up(Object& fire);
  void begin_return();
  void begin_recover();
  void fail();
  bool on_stairs() const;
  // 다른 로봇과 길 나누기
  Vec2 front_center() const { return (a_foot_ + b_foot_) * 0.5; }
  bool same_floor(const Peer& p) const { return std::fabs(p.z - z_) < 1.2; }
  int stop_floor(int dir) const;
  bool claim_free(int lo, int hi, int dir, int* blocker = nullptr) const;
  bool try_claim(int lo, int hi, int dir);
  void release_claim();
  void wait_for(int peer);
  bool pick_retreat(Vec2& out) const;
  int stairs_dir() const;
  Vec2 foot_goal(Vec2 foot, double& reach) const;
  Command traffic(Command cmd);
  // 사람 피하기
  bool same_level(const Mover& p) const { return std::fabs(p.z - (z_ - 0.3)) < 0.9; }
  double mover_speed(int track) const;
  void watch_people();
  void wait_for_person(int track);
  bool stair_hold(int dir);
  bool stairs_clear() const;
  bool person_on_stairs_ahead() const;
  Command avoid_people(Command cmd);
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
  std::vector<int> peer_floors_;   // 다른 로봇이 맡은 층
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
  int restand_fire_ = -1;          // 물을 오래 쏘고도 못 꺼서 자리를 옮긴 불 (그 불은 온전히 보이는 자리만 고른다)
  int restand_count_ = 0;          // 그 불 때문에 자리를 옮기려 한 횟수
  Vec2 restand_pos_;               // 마지막으로 물이 닿지 않았던 자리

  Vec2 stuck_pos_;
  double stuck_yaw_ = 0.0, stuck_t0_ = 0.0, recover_until_ = 0.0;
  double stairs_pause_until_ = 0.0;
  int recover_count_ = 0;

  std::vector<Peer> peers_;        // 이번 틱에 받은 다른 로봇들
  int claim_lo_ = 0, claim_hi_ = 0, claim_dir_ = 0, claim_stop_ = 0;
  bool retreat_ = false;           // 계단 앞 구역에 있다가 마주 오는 로봇에게 자리를 내주려고 구역 밖으로 물러나는 중
  Vec2 retreat_goal_;
  bool waiting_ = false;           // 이번 틱에 다른 로봇을 기다렸다
  int wait_peer_ = -1;
  double wait_t0_ = -1.0;          // 기다리기 시작한 때 (기다리지 않으면 음수)
  bool wait_emitted_ = false;
  double peer_replan_t_ = -1e9;    // 다른 로봇 때문에 마지막으로 길을 다시 찾은 때

  std::vector<Mover> movers_;      // 이번 틱에 받은 사람들
  bool tracking_ = false;          // 사람 추적기가 있다 (Input 의 tracking 이 한 번이라도 켜졌거나 movers 가 왔다)
  double mouth_t0_ = -1.0;         // 계단 앞 구역에 들어선 때 (밖이면 음수). 계단으로 온 층에서는 그 계단에 들어선 때
  double stair_person_t_ = -1e9;   // 계단 안에 사람이 마지막으로 보인 때
  bool waiting_person_ = false;    // 이번 틱에 사람을 기다렸다
  double person_t0_ = -1.0;        // 사람을 기다리기 시작한 때 (기다리지 않으면 음수)
  bool person_emitted_ = false;
  double person_replan_t_ = -1e9;  // 사람 때문에 마지막으로 길을 다시 찾은 때
  double person_last_ = -1e9;      // 사람을 마지막으로 기다린 때
  bool person_skip_ = false;       // 살필 곳으로 가는 길을 사람이 너무 오래 막았다

  std::deque<Event> events_;
};

// 수색할 층들을 로봇들에게 나눈다. 돌려주는 것은 층마다 맡을 로봇의 번호 (floors 와 같은 순서).
// 가장 늦게 끝나는 로봇이 가장 빨리 끝나도록 나누고, 같으면 모두의 시간을 더한 것이 짧은 쪽을 고른다.
// 한 로봇의 시간은 (맡은 층 수 x search_time) + (맡은 가장 높은 층까지 오르내리는 층 수 x stair_time) 로 어림한다.
// 가장 높은 층이 든 묶음이 0번 로봇의 것이다: 0번이 앞장서서 올라가야 뒤따르는 로봇의 길을 막지 않는다.
HOTDOG_API std::vector<int> assign_floors(const std::vector<int>& floors, int robots, double search_time = 320.0,
                                          double stair_time = 19.0);

}  // namespace hotdog
