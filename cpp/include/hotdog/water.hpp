// 물대포의 물 구슬.
//
// 노즐에서 나온 물을 작은 구슬들로 보고 하나하나 포물선으로 날린다. 구슬이 타고 있는 불의 부피에 들어가면
// 그 불의 HP 가 줄고 구슬은 김이 되어 사라진다. 벽이나 바닥, 가구에 먼저 닿으면 튀고 없어진다.
//
// 건물의 모양은 이 라이브러리가 모르므로 한 걸음을 두 단계로 나눈다. begin() 이 구슬을 옮기고 구슬마다 이번에
// 지나간 선분을 내놓으면, 시뮬레이터가 그 선분이 세계의 무엇에 닿는지 알아내 end() 로 알려 준다.
#pragma once

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "hotdog/types.hpp"

namespace hotdog {

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

struct WaterParams {
  double speed = 7.0;          // 노즐을 떠나는 속도 (m/s)
  double rate = 90.0;          // 1 초에 쏘는 구슬 수
  double spread = 0.02;        // 방향의 흩어짐 (rad, 표준편차)
  double speed_jitter = 0.02;  // 속도의 흩어짐 (비율, 표준편차)
  double gravity = 9.81;       // m/s^2
  double lifetime = 3.0;       // 이보다 오래 난 구슬은 없앤다 (s)
  double damage = 1.0 / 3.0;   // 구슬 하나가 불에서 깎는 HP (모두 맞으면 1 초에 30)
  int splash = 2;              // 벽이나 바닥에 맞았을 때 튀는 물방울 수
  double splash_life = 0.22;   // 튄 물방울이 보이는 시간 (s)
  int steam_every = 3;         // 불에 맞은 구슬 몇 개마다 김 한 덩이를 낼지 (0 이면 내지 않는다)
  double steam_life = 0.7;     // 김이 보이는 시간 (s)
  double steam_rise = 0.8;     // 김이 오르는 속도 (m/s)
  int max_particles = 400;
  std::uint32_t seed = 1;
};

enum class ParticleKind : int { Drop = 0, Splash = 1, Steam = 2 };

struct Particle {
  Vec3 pos, prev, vel;
  double age = 0.0;
  double life = 0.0;
  ParticleKind kind = ParticleKind::Drop;
  bool alive = false;
};

// 불이 차지하는 부피: 바닥에 선 원기둥.
struct FireVolume {
  Vec3 base;
  double radius = 0.0;
  double height = 0.0;
  double hp = 0.0;
  long hits = 0;               // 지금까지 맞은 구슬 수
};

struct WaterStats {
  long fired = 0;              // 쏜 구슬
  long hit_fire = 0;           // 불에 맞은 구슬
  long hit_world = 0;          // 벽 · 바닥 · 가구에 맞은 구슬
  long expired = 0;            // 아무 데도 안 맞고 사라진 구슬
  double spray_time = 0.0;     // 물을 쏜 시간 (s)
  double on_target_time = 0.0; // 그 가운데 구슬이 불에 맞고 있던 시간 (s)
};

// 선분 a → b 가 원기둥에 처음 들어가는 곳 t (0 ~ t_max, a + t (b - a)). 들어가지 않으면 false.
HOTDOG_API bool enters(Vec3 a, Vec3 b, const FireVolume& fire, double t_max, double& t);

class HOTDOG_API WaterJet {
 public:
  explicit WaterJet(const WaterParams& params = {});

  const WaterParams& params() const { return p_; }

  // 불 하나를 등록하고 번호를 돌려준다.
  int add_fire(Vec3 base, double radius, double height, double hp);
  int fire_count() const { return static_cast<int>(fires_.size()); }
  const FireVolume& fire(int id) const { return fires_[static_cast<std::size_t>(id)]; }
  void set_fire_hp(int id, double hp) { fires_[static_cast<std::size_t>(id)].hp = hp; }

  // 1단계: 모든 구슬을 dt 만큼 옮긴다. spraying 이면 노즐에서 dir 쪽으로 새 구슬을 낸다 (nozzle_vel 은 노즐 자신의 속도).
  // 세계와 부딪히는지 물어봐야 할 선분의 수를 돌려준다.
  int begin(double dt, bool spraying, Vec3 nozzle, Vec3 dir, Vec3 nozzle_vel = {});
  int segment_count() const { return static_cast<int>(pending_.size()); }
  void segment(int i, Vec3& from, Vec3& to) const;

  // 2단계: 선분 i 가 세계에 닿은 곳 fraction[i] (0~1. 닿지 않았으면 음수나 1 보다 큰 값)과 닿은 면의 법선
  // normal[3 i .. 3 i + 2] (없으면 nullptr)을 받아, 불에 맞은 구슬과 벽에 맞은 구슬을 처리한다.
  void end(const double* fraction, const double* normal = nullptr);

  // end() 에서 이번에 구슬을 맞은 불의 번호들.
  const std::vector<int>& hit_fires() const { return hit_ids_; }
  const std::vector<Particle>& particles() const { return particles_; }
  int alive() const;
  const WaterStats& stats() const { return stats_; }
  void clear();                // 날고 있는 것을 모두 없앤다 (불의 HP 와 통계는 그대로)

 private:
  Particle* spawn(ParticleKind kind, int* index = nullptr);

  WaterParams p_;
  std::vector<Particle> particles_;
  std::vector<FireVolume> fires_;
  std::vector<int> pending_;   // 이번 걸음에 선분을 낸 구슬들 (particles_ 의 번호)
  std::vector<int> hit_ids_;
  WaterStats stats_;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
  double emit_ = 0.0;          // 아직 구슬 하나가 못 된 물의 양
  double dt_ = 0.0;
  int cursor_ = 0;
};

}  // namespace hotdog
