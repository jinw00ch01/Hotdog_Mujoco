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

#define HD_ABI_VERSION 2

typedef struct hd_mission hd_mission;

typedef struct hd_config {
  int32_t floors;
  int32_t top_floor;
  int32_t return_home;
  int32_t reserved;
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
  double water_speed;
  double fall_up_z;
} hd_config;

typedef struct hd_detection {
  int32_t kind;            /* 0 불, 1 연기, 2 사람 */
  int32_t reserved;
  double x, y, z, size;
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
} hd_output;

typedef struct hd_object {
  int32_t id, kind, floor, status;     /* status: 0 그대로, 1 꺼짐, 2 포기 */
  double x, y, z, size, first_seen, last_seen;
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

HD_API int hd_abi_version(void);
HD_API int hd_sizeof(int which);       /* 0 config, 1 detection, 2 input, 3 output, 4 object, 5 event, 6 viewpoint */
HD_API void hd_default_config(hd_config* cfg);

HD_API hd_mission* hd_mission_create(const hd_config* cfg);
HD_API void hd_mission_destroy(hd_mission* m);
/* occ, high: ny 줄 x nx 칸 (줄 먼저). high 는 NULL 이어도 된다. */
HD_API void hd_mission_set_floor_map(hd_mission* m, int floor, int nx, int ny, double res, double x0, double y0,
                                     const uint8_t* occ, const uint8_t* high);
HD_API void hd_mission_set_viewpoints(hd_mission* m, int floor, const hd_viewpoint* pts, int n);
/* xy: a_foot, a_top, b_top, b_foot 순서로 8개 */
HD_API void hd_mission_set_stairs(hd_mission* m, const double* xy);
HD_API void hd_mission_set_home(hd_mission* m, double x, double y);
HD_API void hd_mission_start(hd_mission* m, int floor, double x, double y, double time);
HD_API void hd_mission_set_paused(hd_mission* m, int paused);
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

#ifdef __cplusplus
}
#endif

#endif  /* HOTDOG_C_API_H_ */
