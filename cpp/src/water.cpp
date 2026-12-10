#include "hotdog/water.hpp"

#include <algorithm>

namespace hotdog {

bool enters(Vec3 a, Vec3 b, const FireVolume& fire, double t_max, double& t) {
  const Vec3 d = b - a;
  double t0 = 0.0, t1 = t_max;
  // 원기둥은 높이 구간과 무한 원기둥의 겹침이다. 선분이 두 구간에 함께 들어 있는 범위를 구한다.
  const double z0 = fire.base.z, z1 = fire.base.z + fire.height;
  if (std::fabs(d.z) < 1e-12) {
    if (a.z < z0 || a.z > z1) return false;
  } else {
    double ta = (z0 - a.z) / d.z, tb = (z1 - a.z) / d.z;
    if (ta > tb) std::swap(ta, tb);
    t0 = std::max(t0, ta);
    t1 = std::min(t1, tb);
    if (t0 > t1) return false;
  }
  const double px = a.x - fire.base.x, py = a.y - fire.base.y;
  const double qa = d.x * d.x + d.y * d.y;
  const double qb = 2.0 * (px * d.x + py * d.y);
  const double qc = px * px + py * py - fire.radius * fire.radius;
  if (qa < 1e-12) {
    if (qc > 0.0) return false;
  } else {
    const double disc = qb * qb - 4.0 * qa * qc;
    if (disc < 0.0) return false;
    const double s = std::sqrt(disc);
    t0 = std::max(t0, (-qb - s) / (2.0 * qa));
    t1 = std::min(t1, (-qb + s) / (2.0 * qa));
    if (t0 > t1) return false;
  }
  t = t0;
  return true;
}

WaterJet::WaterJet(const WaterParams& params) : p_(params), rng_(params.seed) {
  particles_.reserve(static_cast<std::size_t>(std::max(p_.max_particles, 1)));   // 다시 잡지 않으므로 포인터가 유지된다
}

int WaterJet::add_fire(Vec3 base, double radius, double height, double hp) {
  FireVolume f;
  f.base = base;
  f.radius = radius;
  f.height = height;
  f.hp = hp;
  fires_.push_back(f);
  return static_cast<int>(fires_.size()) - 1;
}

Particle* WaterJet::spawn(ParticleKind kind, int* index) {
  const int n = static_cast<int>(particles_.size());
  int slot = -1;
  for (int k = 0; k < n; ++k) {
    const int i = (cursor_ + k) % n;
    if (!particles_[static_cast<std::size_t>(i)].alive) {
      slot = i;
      break;
    }
  }
  if (slot < 0) {
    if (n >= p_.max_particles) return nullptr;
    particles_.emplace_back();
    slot = n;
  }
  cursor_ = slot + 1;
  Particle& q = particles_[static_cast<std::size_t>(slot)];
  q = Particle{};
  q.kind = kind;
  q.alive = true;
  if (index != nullptr) *index = slot;
  return &q;
}

int WaterJet::begin(double dt, bool spraying, Vec3 nozzle, Vec3 dir, Vec3 nozzle_vel) {
  pending_.clear();
  dt_ = dt;
  const Vec3 g{0.0, 0.0, -p_.gravity};
  for (int i = 0; i < static_cast<int>(particles_.size()); ++i) {
    Particle& q = particles_[static_cast<std::size_t>(i)];
    if (!q.alive) continue;
    q.age += dt;
    switch (q.kind) {
      case ParticleKind::Drop:
        q.prev = q.pos;
        q.pos = q.pos + q.vel * dt + g * (0.5 * dt * dt);      // 등가속도라 이 식이 정확하다
        q.vel = q.vel + g * dt;
        pending_.push_back(i);
        break;
      case ParticleKind::Splash:
        q.pos = q.pos + q.vel * dt + g * (0.5 * dt * dt);
        q.vel = q.vel + g * dt;
        if (q.age > q.life) q.alive = false;
        break;
      case ParticleKind::Steam:
        q.pos = q.pos + q.vel * dt;
        if (q.age > q.life) q.alive = false;
        break;
    }
  }
  if (!spraying) return static_cast<int>(pending_.size());

  stats_.spray_time += dt;
  const double len = norm(dir);
  if (len < 1e-9) return static_cast<int>(pending_.size());
  dir = dir * (1.0 / len);
  Vec3 u = cross(dir, std::fabs(dir.z) < 0.9 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0});
  u = u * (1.0 / norm(u));
  const Vec3 v = cross(dir, u);
  emit_ += p_.rate * dt;
  const int n = static_cast<int>(emit_);
  emit_ -= n;
  for (int k = 0; k < n; ++k) {
    // 구슬들이 dt 동안 고르게 나왔다고 본다: 이 구슬은 노즐을 떠난 지 tau 만큼 지났다
    const double tau = dt * (k + 0.5) / n;
    Vec3 w = dir + (u * gauss_(rng_) + v * gauss_(rng_)) * p_.spread;
    w = w * (1.0 / norm(w));
    const Vec3 v0 = w * (p_.speed * (1.0 + p_.speed_jitter * gauss_(rng_))) + nozzle_vel;
    int index = -1;
    Particle* q = spawn(ParticleKind::Drop, &index);
    if (q == nullptr) break;
    q->prev = nozzle;
    q->pos = nozzle + v0 * tau + g * (0.5 * tau * tau);
    q->vel = v0 + g * tau;
    q->age = tau;
    q->life = p_.lifetime;
    pending_.push_back(index);
    ++stats_.fired;
  }
  return static_cast<int>(pending_.size());
}

void WaterJet::segment(int i, Vec3& from, Vec3& to) const {
  const Particle& q = particles_[static_cast<std::size_t>(pending_[static_cast<std::size_t>(i)])];
  from = q.prev;
  to = q.pos;
}

void WaterJet::end(const double* fraction, const double* normal) {
  hit_ids_.clear();
  bool on_target = false;
  for (std::size_t k = 0; k < pending_.size(); ++k) {
    Particle& q = particles_[static_cast<std::size_t>(pending_[k])];
    const double f = fraction != nullptr ? fraction[k] : -1.0;
    const bool blocked = f >= 0.0 && f <= 1.0;
    const double t_max = blocked ? f : 1.0;

    // 벽보다 먼저 닿는, 타고 있는 불
    int best = -1;
    double best_t = 2.0;
    for (int i = 0; i < static_cast<int>(fires_.size()); ++i) {
      const FireVolume& fire = fires_[static_cast<std::size_t>(i)];
      double t = 0.0;
      if (fire.hp > 0.0 && enters(q.prev, q.pos, fire, t_max, t) && t < best_t) {
        best = i;
        best_t = t;
      }
    }
    if (best >= 0) {
      FireVolume& fire = fires_[static_cast<std::size_t>(best)];
      fire.hp -= p_.damage;
      ++fire.hits;
      ++stats_.hit_fire;
      on_target = true;
      if (std::find(hit_ids_.begin(), hit_ids_.end(), best) == hit_ids_.end()) hit_ids_.push_back(best);
      if (p_.steam_every > 0 && stats_.hit_fire % p_.steam_every == 0) {
        // 구슬이 김 한 덩이가 되어 떠오른다
        q.pos = q.prev + (q.pos - q.prev) * best_t;
        q.vel = {0.15 * gauss_(rng_), 0.15 * gauss_(rng_), p_.steam_rise};
        q.kind = ParticleKind::Steam;
        q.age = 0.0;
        q.life = p_.steam_life;
      } else {
        q.alive = false;
      }
    } else if (blocked) {
      ++stats_.hit_world;
      const Vec3 at = q.prev + (q.pos - q.prev) * f;
      Vec3 n{0.0, 0.0, 1.0};
      if (normal != nullptr) {
        const Vec3 given{normal[3 * k], normal[3 * k + 1], normal[3 * k + 2]};
        if (norm(given) > 0.5) n = given * (1.0 / norm(given));
      }
      if (dot(n, q.vel) > 0.0) n = n * -1.0;               // 구슬이 온 쪽을 보는 법선
      const Vec3 bounce = q.vel - n * (2.0 * dot(q.vel, n));
      q.alive = false;
      for (int j = 0; j < p_.splash; ++j) {
        Particle* s = spawn(ParticleKind::Splash);
        if (s == nullptr) break;
        s->pos = at + n * 0.01;
        s->vel = bounce * 0.12 + n * (0.5 + 0.3 * std::fabs(gauss_(rng_))) +
                 Vec3{gauss_(rng_), gauss_(rng_), gauss_(rng_)} * 0.45;
        s->life = p_.splash_life * (0.7 + 0.3 * std::fabs(gauss_(rng_)));
      }
    } else if (q.age > q.life || q.pos.z < -10.0) {
      q.alive = false;
      ++stats_.expired;
    }
  }
  if (on_target) stats_.on_target_time += dt_;
  pending_.clear();
}

int WaterJet::alive() const {
  return static_cast<int>(std::count_if(particles_.begin(), particles_.end(), [](const Particle& q) { return q.alive; }));
}

void WaterJet::clear() {
  particles_.clear();
  pending_.clear();
  hit_ids_.clear();
  emit_ = 0.0;
  cursor_ = 0;
}

}  // namespace hotdog
