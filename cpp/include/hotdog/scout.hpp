// 정찰 드론: 건물 밖을 한 번 훑어 어느 층에 불이 났는지, 연기 · 불 · 사람이 어디 보이는지 정리한다.
//
//   Idle → Takeoff → Ascend → Roof → Descend → Watch
//
//   Takeoff  이착륙장에서 곧게 떠오른다
//   Ascend   남쪽 유리 외벽 앞, 가까운 쪽 열을 따라 1층 높이에서 꼭대기까지 올라가며 창 너머를 본다
//   Roof     옥상 한가운데 위로 가서 잠깐 머물며 아래를 본다 (옥상으로 대피한 사람)
//   Descend  반대쪽 열을 따라 내려오며 한 번 더 본다 (같은 층을 다른 각도에서)
//   Watch    정찰 끝. 불이 난 층들이 보이는 자리에 떠서 지켜본다 (HUD 의 드론 화면)
//
// 이 클래스는 시뮬레이터를 모른다. 매 틱 드론의 자리와 인식 결과를 받고, 다음에 갈 자리 · 방향 · 속도를 낸다.
// 비행 자체(자세 제어, 로터 추력)는 받는 쪽이 한다.
//
// 인식 결과는 본 것마다 여러 번 들어오므로 같은 것끼리 묶는다 (Sighting). confirm 번 이상 보인 것만 믿는다.
// 불이나 실내 연기가 확인된 층이 "화재 층" 이고, 지상 로봇이 갈 층이다. 창밖으로 새는 연기는 외벽을 따라 두 층쯤
// 올라가서 층이 분명하지 않으므로 화재 층을 정하는 데는 쓰지 않고 보고에만 넣는다.
#pragma once

#include <deque>
#include <map>
#include <vector>

#include "hotdog/mission.hpp"
#include "hotdog/types.hpp"

namespace hotdog {

enum class ScoutState : int { Idle = 0, Takeoff = 1, Ascend = 2, Roof = 3, Descend = 4, Watch = 5 };

enum class ScoutEventType : int {
  Start = 0, FireSeen = 1, SmokeSeen = 2, PersonSeen = 3, PlumeSeen = 4, FireFloor = 5, ScanDone = 6,
  StateChange = 7,
};

struct ScoutConfig {
  int floors = 10;
  double floor_height = 2.7;       // 층고 (m)
  double size_x = 24.0;            // 건물 바닥 크기 (m). 남쪽 외벽은 y = 0 에 x 0 ~ size_x 로 서 있다
  double size_y = 14.0;
  double standoff = 9.0;           // 외벽에서 떨어져 나는 거리 (m)
  double column = 0.25;            // 두 열의 자리: 외벽 폭의 이 비율과 (1 - 이 비율)
  double low = 1.5;                // 훑기 시작하는 높이 (m)
  double above_top = 1.0;          // 꼭대기 층 천장보다 이만큼 위까지 올라간다 (m)
  double roof_height = 9.0;        // 옥상 위를 지날 때 옥상 바닥에서의 높이 (m)
  double roof_hover = 1.5;         // 옥상 한가운데 위에서 머무는 시간 (s)
  double scan_speed = 3.0;         // 외벽을 훑는 속도 (m/s)
  double transit_speed = 4.0;      // 그 밖의 구간 속도 (m/s)
  double watch_distance = 15.0;    // 지켜보는 자리: 외벽에서의 거리 (m)
  double reach = 0.5;              // 목표에 이만큼 다가가면 다음 구간으로 (m)
  int confirm = 3;                 // 이만큼 여러 번 보여야 믿는다
  double fire_merge = 1.5;         // 같은 층에서 이 거리 안이면 같은 것으로 묶는다 (m)
  double person_merge = 1.5;
  double smoke_merge = 3.5;
  double plume_merge = 2.0;        // 창밖 연기는 외벽을 따라 가로로 이 거리 안이면 같은 줄기다 (m)
};

struct ScoutDetection {
  Kind kind = Kind::Fire;
  double x = 0.0, y = 0.0, z = 0.0;   // 세계 좌표 (m)
  double size = 0.0;
  int floor = 0;                       // 인식 쪽이 높이로 정한 층 (옥상은 floors + 1, 모르면 0)
  bool outside = false;                // 건물 밖에 있는 것 (창밖으로 새는 연기)
  int track = 0;                       // 사람: 같은 사람이면 같은 번호 (모르면 0)
};

struct Sighting {
  int id = 0;
  Kind kind = Kind::Fire;
  int floor = 0;                       // 창밖 연기는 새어 나오는 층 (아직 모르면 0)
  bool outside = false;
  double x = 0.0, y = 0.0, z = 0.0, size = 0.0;
  int frames = 0;                      // 보인 횟수
  bool confirmed = false;
  double first_seen = 0.0, last_seen = 0.0;
  int track = 0;                       // 사람: 추적 번호 (없으면 0). 번호가 있는 사람의 자리와 층은 마지막으로 본 곳이다
  std::map<int, int> floor_frames;     // 창밖 연기: 층마다 그 층으로 보인 횟수 (안에서만 쓴다)
};

struct ScoutEvent {
  ScoutEventType type = ScoutEventType::Start;
  int floor = 0;
  int id = 0;                          // Sighting 번호, StateChange 면 새 상태
  double x = 0.0, y = 0.0, time = 0.0;
};

struct ScoutInput {
  double time = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;    // 드론 자리 (m)
  const ScoutDetection* det = nullptr;
  int n_det = 0;
  bool det_fresh = false;              // 이번 틱에 새 인식 결과가 들어왔는가
};

struct ScoutOutput {
  double x = 0.0, y = 0.0, z = 0.0;    // 갈 자리
  double yaw = 0.0;                    // 바라볼 방향 (건물 쪽)
  double speed = 0.0;                  // 그 자리로 가는 속도 한도 (m/s)
  ScoutState state = ScoutState::Idle;
  int leg = 0;                         // 지금 가고 있는 구간 번호
  double progress = 0.0;               // 정찰이 얼마나 진행됐는지 (0 ~ 1)
};

struct FloorSummary {
  int floor = 0;
  int fires = 0, smokes = 0, people = 0, plumes = 0;
};

class HOTDOG_API Scout {
 public:
  explicit Scout(const ScoutConfig& cfg = ScoutConfig());

  // pad: 이착륙장 (드론이 지금 앉아 있는 자리).
  void start(Vec2 pad, double time);
  ScoutOutput step(const ScoutInput& in);

  ScoutState state() const { return state_; }
  bool scan_done() const { return state_ == ScoutState::Watch; }
  const ScoutConfig& config() const { return cfg_; }
  const std::vector<Sighting>& sightings() const { return sightings_; }
  // 불이나 실내 연기가 확인된 층들 (오름차순). 정찰이 끝난 뒤에는 바뀌지 않는다.
  std::vector<int> fire_floors() const;
  // 확인된 것을 층마다 센 것 (무엇이든 하나라도 있는 층만, 오름차순).
  std::vector<FloorSummary> summary() const;
  bool poll_event(ScoutEvent& out);

 private:
  struct Leg {
    double x, y, z, speed;
    ScoutState state;
    double hold;                       // 닿은 뒤 머무는 시간 (s)
  };

  void emit(ScoutEventType type, int floor, int id, double x, double y);
  void absorb(const ScoutInput& in);
  Sighting* associate(const ScoutDetection& d);
  void confirm(Sighting& s);
  void set_state(ScoutState s);
  std::vector<int> live_fire_floors() const;
  Leg watch_leg() const;

  ScoutConfig cfg_;
  ScoutState state_ = ScoutState::Idle;
  std::vector<Leg> legs_;
  int leg_ = 0;
  double now_ = 0.0, hold_until_ = -1.0, path_total_ = 1.0, path_done_ = 0.0;
  Vec2 pad_;
  std::vector<Sighting> sightings_;
  std::vector<int> fire_floors_;       // 알려 준 화재 층 (FireFloor 이벤트를 한 번씩만 내려고)
  std::vector<int> final_floors_;      // 정찰이 끝났을 때의 화재 층
  bool final_ = false;
  int next_id_ = 1;
  std::deque<ScoutEvent> events_;
};

}  // namespace hotdog
