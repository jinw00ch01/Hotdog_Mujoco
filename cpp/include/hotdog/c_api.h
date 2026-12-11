/* hotdog_core 의 C 인터페이스. 파이썬(ctypes)에서 부른다. 구조체는 모두 평범한 C 구조체다. */
#ifndef HOTDOG_C_API_H_
#define HOTDOG_C_API_H_

#include <stdint.h>

#if defined(_WIN32)
#define HD_API __declspec(dllexport)
#else
#define HD_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define HD_ABI_VERSION 6

typedef struct hd_mission hd_mission;

typedef struct hd_config {
  int32_t floors;
  int32_t top_floor;
  int32_t return_home;
  int32_t id;              /* 로봇이 여러 대일 때 이 로봇의 번호 (작은 쪽이 먼저 간다) */
  double walk_speed;
  double stair_speed;
  double turn_rate;
  double robot_radius;
  double standoff;
  double fire_margin;
  double person_margin;
  double scan_angle;
  double acquire_time;
  double fire_gone_time;
  double extinguish_timeout;
  double stairs_timeout;
  double stuck_time;
  double nozzle_height;
  double cannon_forward;
  double barrel_length;
  double water_speed;
  double fall_up_z;
  double front_radius;     /* 계단 앞 구역의 반지름 */
  double peer_ahead;
  double peer_block;
  double peer_radius;
  double peer_patience;
  double peer_timeout;
  double person_radius;    /* 움직이는 사람 */
  double person_still_radius;
  double person_ahead;
  double person_block;
  double person_still_block;
  double person_lead;
  double person_timeout;
  double stair_hold_up;    /* 계단 앞 어귀에서 머무는 시간 (0 이면 머물지 않는다) */
  double stair_hold_down;
  double stair_clear;
  double stair_gap;
} hd_config;

typedef struct hd_detection {
  int32_t kind;            /* 0 불, 1 연기, 2 사람 */
  int32_t track;           /* 사람: 같은 사람이면 같은 번호 (모르면 0) */
  double x, y, z, size;
  int32_t upright;         /* 사람: 서 있거나 걷는 사람이면 1, 쓰러진 사람이면 0 */
  int32_t reserved;
} hd_detection;

typedef struct hd_input {
  double time, x, y, z, yaw, up_z;
  const hd_detection* det;
  int32_t n_det;
  int32_t det_fresh;
} hd_input;

typedef struct hd_output {
  double vx, vy, wz;
  double pan, tilt;
  double goal_x, goal_y;
  int32_t spray;
  int32_t state;
  int32_t floor;
  int32_t target;
  int32_t viewpoints_done;
  int32_t viewpoints_total;
  int32_t claim_lo, claim_hi;          /* 이 로봇의 계단 차지 (없으면 0) */
  int32_t claim_dir, claim_stop;
  int32_t waiting;                     /* 다른 로봇을 기다리는 중 */
  int32_t waiting_person;              /* 사람이 지나가기를 기다리는 중 */
} hd_output;

/* 다른 로봇이 알려 온 것 (그 로봇의 hd_output 과 자세에서 만든다) */
typedef struct hd_peer {
  int32_t id;
  int32_t claim_lo, claim_hi;
  int32_t claim_dir, claim_stop;
  int32_t reserved;
  double x, y, z;
} hd_peer;

/* 지금 보이는 사람 (서 있거나 걷는 사람) */
typedef struct hd_mover {
  int32_t id;                          /* 추적 번호 (hd_detection 의 track 과 같은 번호) */
  int32_t reserved;
  double x, y, z;                      /* 발 자리 */
  double vx, vy;
} hd_mover;

typedef struct hd_object {
  int32_t id, kind, floor, status;     /* status: 0 그대로, 1 꺼짐, 2 포기 */
  double x, y, z, size, first_seen, last_seen;
  int32_t track, moving;               /* 사람: 추적 번호, 걸어 다니는 것을 보았는가 */
} hd_object;

typedef struct hd_event {
  int32_t type, floor, id, reserved;
  double x, y, time;
} hd_event;

typedef struct hd_viewpoint {
  double x, y;
  int32_t scan;
  int32_t state;                       /* 0 아직, 1 다녀옴, 2 건너뜀 */
} hd_viewpoint;

typedef struct hd_water hd_water;

typedef struct hd_water_config {
  double speed;            /* 노즐을 떠나는 속도 (m/s) */
  double rate;             /* 1 초에 쏘는 구슬 수 */
  double spread;           /* 방향의 흩어짐 (rad) */
  double speed_jitter;
  double gravity;
  double lifetime;
  double damage;           /* 구슬 하나가 불에서 깎는 HP */
  double splash_life;
  double steam_life;
  double steam_rise;
  int32_t splash;
  int32_t steam_every;
  int32_t max_particles;
  uint32_t seed;
} hd_water_config;

typedef struct hd_water_stats {
  int64_t fired, hit_fire, hit_world, expired;
  double spray_time, on_target_time;
} hd_water_stats;

/* 정찰 드론 (hotdog/scout.hpp) */
typedef struct hd_scout hd_scout;

typedef struct hd_scout_config {
  int32_t floors;
  int32_t confirm;         /* 이만큼 여러 번 보여야 믿는다 */
  double floor_height;
  double size_x, size_y;   /* 건물 바닥 크기. 남쪽 외벽은 y = 0 */
  double standoff;         /* 외벽에서 떨어져 나는 거리 */
  double column;           /* 두 열의 자리: 외벽 폭의 이 비율과 (1 - 이 비율) */
  double low;              /* 훑기 시작하는 높이 */
  double above_top;
  double roof_height;      /* 옥상 위를 지날 때 옥상 바닥에서의 높이 */
  double roof_hover;
  double scan_speed, transit_speed;
  double watch_distance;
  double reach;
  double fire_merge, person_merge, smoke_merge, plume_merge;
} hd_scout_config;

typedef struct hd_scout_detection {
  int32_t kind;            /* 0 불, 1 연기, 2 사람 */
  int32_t floor;           /* 인식 쪽이 높이로 정한 층 (옥상은 floors + 1, 모르면 0) */
  int32_t outside;         /* 건물 밖에 있는 것 (창밖으로 새는 연기) */
  int32_t track;           /* 사람: 같은 사람이면 같은 번호 (모르면 0) */
  double x, y, z, size;
} hd_scout_detection;

typedef struct hd_scout_input {
  double time, x, y, z;
  const hd_scout_detection* det;
  int32_t n_det;
  int32_t det_fresh;
} hd_scout_input;

typedef struct hd_scout_output {
  double x, y, z, yaw, speed, progress;
  int32_t state;           /* 0 대기, 1 이륙, 2 상승, 3 옥상, 4 하강, 5 지켜봄 */
  int32_t leg;
} hd_scout_output;

typedef struct hd_sighting {
  int32_t id, kind, floor, outside, frames, confirmed;
  double x, y, z, size, first_seen, last_seen;
  int32_t track, reserved;             /* 사람: 추적 번호 (없으면 0) */
} hd_sighting;

typedef struct hd_floor_summary {
  int32_t floor, fires, smokes, people, plumes, reserved;
} hd_floor_summary;

HD_API int hd_abi_version(void);
/* 0 config, 1 detection, 2 input, 3 output, 4 object, 5 event, 6 viewpoint, 7 water_config, 8 water_stats,
   9 scout_config, 10 scout_detection, 11 scout_input, 12 scout_output, 13 sighting, 14 floor_summary, 15 peer,
   16 mover */
HD_API int hd_sizeof(int which);
HD_API void hd_default_config(hd_config* cfg);

HD_API hd_mission* hd_mission_create(const hd_config* cfg);
HD_API void hd_mission_destroy(hd_mission* m);
/* occ, high: ny 줄 x nx 칸 (줄 먼저). high 는 NULL 이어도 된다. */
HD_API void hd_mission_set_floor_map(hd_mission* m, int floor, int nx, int ny, double res, double x0, double y0,
                                     const uint8_t* occ, const uint8_t* high);
HD_API void hd_mission_set_viewpoints(hd_mission* m, int floor, const hd_viewpoint* pts, int n);
/* xy: a_foot, a_top, b_top, b_foot 순서로 8개 */
HD_API void hd_mission_set_stairs(hd_mission* m, const double* xy);
/* box: 계단실의 x0, y0, x1, y1 */
HD_API void hd_mission_set_stair_zone(hd_mission* m, const double* box);
/* 수색할 층들. n 이 0 이면 시작한 층부터 top_floor 까지 모두 */
HD_API void hd_mission_set_targets(hd_mission* m, const int32_t* floors, int n);
/* 다른 로봇이 맡은 층들: 그 층을 지나가다 본 불은 계단 앞을 막는 것만 끈다 */
HD_API void hd_mission_set_peer_floors(hd_mission* m, const int32_t* floors, int n);
/* 다른 로봇이 (floor, x, y) 의 불을 껐다고 알려 왔다 */
HD_API void hd_mission_note_fire_out(hd_mission* m, int floor, double x, double y, double size);
HD_API void hd_mission_set_home(hd_mission* m, double x, double y);
HD_API void hd_mission_start(hd_mission* m, int floor, double x, double y, double time);
HD_API void hd_mission_set_paused(hd_mission* m, int paused);
/* 다른 로봇들의 자리와 계단 차지. 다음 hd_mission_step 부터 쓴다 (다시 부를 때까지 그대로). n 이 0 이면 혼자다. */
HD_API void hd_mission_set_peers(hd_mission* m, const hd_peer* peers, int n);
/* 지금 보이는 사람들. 다음에 다시 부를 때까지 step 마다 이 목록을 쓴다 (비우려면 n = 0).
   한 번도 부르지 않으면 사람 추적기가 없는 것으로 보고, 서 있는 사람도 지도에 접근 금지 구역으로 둔다. */
HD_API void hd_mission_set_people(hd_mission* m, const hd_mover* people, int n);
HD_API void hd_mission_step(hd_mission* m, const hd_input* in, hd_output* out);

HD_API int hd_mission_objects(hd_mission* m, hd_object* out, int max);
HD_API int hd_mission_path(hd_mission* m, double* xy, int max_points);
HD_API int hd_mission_viewpoints(hd_mission* m, int floor, hd_viewpoint* out, int max);
HD_API int hd_mission_poll_event(hd_mission* m, hd_event* out);
/* 그 층 지도에서 칸마다 막힌 칸까지의 거리 (m). out 은 ny * nx 개. 지도가 없으면 0 을 돌려준다. */
HD_API int hd_mission_clearance(hd_mission* m, int floor, float* out, int n);

/* 지도 하나에서 길 찾기 (시험과 그림용). 길의 점 개수를 돌려준다 (못 찾으면 0). */
HD_API int hd_plan(int nx, int ny, double res, double x0, double y0, const uint8_t* occ, double radius,
                   double sx, double sy, double gx, double gy, double* xy, int max_points);
HD_API double hd_aim_tilt(double d, double dz, double water_speed);
/* 층 n 개를 로봇 robots 대에게 나눈다. owner 에 층마다 맡을 로봇의 번호를 쓴다 (0번이 가장 높은 층을 맡는다).
   search_time, stair_time 이 0 이하면 기본값을 쓴다. */
HD_API void hd_assign_floors(const int32_t* floors, int n, int robots, double search_time, double stair_time,
                             int32_t* owner);

/* 물대포의 물 구슬 (hotdog/water.hpp). 한 걸음은 begin → (세계와의 충돌 검사) → end 순서다. */
HD_API void hd_water_default_config(hd_water_config* cfg);
HD_API hd_water* hd_water_create(const hd_water_config* cfg);
HD_API void hd_water_destroy(hd_water* w);
/* 바닥 (x, y, z) 에 선 반지름 radius, 높이 height 의 불. 번호를 돌려준다. */
HD_API int hd_water_add_fire(hd_water* w, double x, double y, double z, double radius, double height, double hp);
HD_API double hd_water_fire_hp(hd_water* w, int id);
HD_API void hd_water_set_fire_hp(hd_water* w, int id, double hp);
/* nozzle, dir, vel: 3개씩. seg 에 선분(시작 xyz, 끝 xyz)을 max 개까지 써 주고 선분 수를 돌려준다. */
HD_API int hd_water_begin(hd_water* w, double dt, int spraying, const double* nozzle, const double* dir,
                          const double* vel, double* seg, int max);
/* fraction: 선분마다 세계에 닿은 곳 (0~1, 안 닿았으면 음수). normal: 선분마다 닿은 면의 법선 3개 (NULL 가능). */
HD_API void hd_water_end(hd_water* w, const double* fraction, const double* normal, int n);
/* 이번 end 에서 구슬을 맞은 불의 번호들. 개수를 돌려준다. */
HD_API int hd_water_hit_fires(hd_water* w, int32_t* ids, int max);
/* 살아 있는 알갱이의 위치(xyz)와 종류(0 구슬, 1 튄 물방울, 2 김). 개수를 돌려준다. */
HD_API int hd_water_particles(hd_water* w, double* xyz, int32_t* kind, int max);
HD_API void hd_water_get_stats(hd_water* w, hd_water_stats* out);
HD_API void hd_water_clear(hd_water* w);

/* 정찰 드론. 이벤트는 hd_event 에 담는다 (type: 0 시작, 1 불, 2 연기, 3 사람, 4 창밖 연기, 5 화재 층, 6 정찰 끝,
   7 상태 바뀜. id 는 본 것의 번호, 상태 바뀜이면 새 상태). */
HD_API void hd_scout_default_config(hd_scout_config* cfg);
HD_API hd_scout* hd_scout_create(const hd_scout_config* cfg);
HD_API void hd_scout_destroy(hd_scout* s);
HD_API void hd_scout_start(hd_scout* s, double pad_x, double pad_y, double time);
HD_API void hd_scout_step(hd_scout* s, const hd_scout_input* in, hd_scout_output* out);
HD_API int hd_scout_sightings(hd_scout* s, hd_sighting* out, int max);
/* 불이나 실내 연기가 확인된 층들 (오름차순). 개수를 돌려준다. */
HD_API int hd_scout_fire_floors(hd_scout* s, int32_t* out, int max);
HD_API int hd_scout_summary(hd_scout* s, hd_floor_summary* out, int max);
HD_API int hd_scout_poll_event(hd_scout* s, hd_event* out);

#ifdef __cplusplus
}
#endif

#endif  /* HOTDOG_C_API_H_ */
