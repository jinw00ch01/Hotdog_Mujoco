// 공통 자료형.
#pragma once

#include <cmath>

#if defined(_WIN32)
#define HOTDOG_API __declspec(dllexport)
#else
#define HOTDOG_API __attribute__((visibility("default")))
#endif

namespace hotdog {

constexpr double kPi = 3.14159265358979323846;

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }
inline double dist(Vec2 a, Vec2 b) { return norm(a - b); }

// 각도를 -pi ~ pi 로.
inline double wrap(double a) { return std::remainder(a, 2.0 * kPi); }
inline double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// 몸 기준 속도 명령: 앞 (m/s), 왼쪽 (m/s), 왼쪽으로 회전 (rad/s). 보행 정책이 받는 것과 같다.
struct Command {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

}  // namespace hotdog
