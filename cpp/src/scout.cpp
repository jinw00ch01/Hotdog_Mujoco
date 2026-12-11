#include "hotdog/scout.hpp"

#include <algorithm>
#include <cmath>

namespace hotdog {

namespace {

ScoutEventType seen_event(const Sighting& s) {
  if (s.outside) return ScoutEventType::PlumeSeen;
  switch (s.kind) {
    case Kind::Fire: return ScoutEventType::FireSeen;
    case Kind::Person: return ScoutEventType::PersonSeen;
    default: return ScoutEventType::SmokeSeen;
  }
}

double dist3(double ax, double ay, double az, double bx, double by, double bz) {
  return std::sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by) + (az - bz) * (az - bz));
}

}  // namespace

Scout::Scout(const ScoutConfig& cfg) : cfg_(cfg) {}

void Scout::emit(ScoutEventType type, int floor, int id, double x, double y) {
  events_.push_back({type, floor, id, x, y, now_});
}

bool Scout::poll_event(ScoutEvent& out) {
  if (events_.empty()) return false;
  out = events_.front();
  events_.pop_front();
  return true;
}

void Scout::set_state(ScoutState s) {
  if (s == state_) return;
  state_ = s;
  emit(ScoutEventType::StateChange, 0, static_cast<int>(s), 0.0, 0.0);
}

void Scout::start(Vec2 pad, double time) {
  now_ = time;
  pad_ = pad;
  sightings_.clear();
  fire_floors_.clear();
  final_floors_.clear();
  final_ = false;
  next_id_ = 1;
  hold_until_ = -1.0;
  const double top = cfg_.floors * cfg_.floor_height;                // 옥상 바닥 높이
  const double y = -cfg_.standoff;
  double xa = cfg_.column * cfg_.size_x, xb = (1.0 - cfg_.column) * cfg_.size_x;
  if (std::abs(pad.x - xb) < std::abs(pad.x - xa)) std::swap(xa, xb);   // 이착륙장에서 가까운 열부터
  legs_.clear();
  legs_.push_back({pad.x, pad.y, cfg_.low, cfg_.transit_speed, ScoutState::Takeoff, 0.0});
  legs_.push_back({xa, y, cfg_.low, cfg_.transit_speed, ScoutState::Ascend, 0.0});
  legs_.push_back({xa, y, top + cfg_.above_top, cfg_.scan_speed, ScoutState::Ascend, 0.0});
  legs_.push_back({cfg_.size_x / 2, cfg_.size_y / 2, top + cfg_.roof_height, cfg_.transit_speed, ScoutState::Roof,
                   cfg_.roof_hover});
  legs_.push_back({xb, y, top + cfg_.above_top, cfg_.transit_speed, ScoutState::Descend, 0.0});
  legs_.push_back({xb, y, cfg_.low, cfg_.scan_speed, ScoutState::Descend, 0.0});
  path_total_ = 0.0;
  double px = pad.x, py = pad.y, pz = 0.0;
  for (const Leg& l : legs_) {
    path_total_ += dist3(px, py, pz, l.x, l.y, l.z);
    px = l.x, py = l.y, pz = l.z;
  }
  path_done_ = 0.0;
  leg_ = 0;
  state_ = ScoutState::Idle;
  emit(ScoutEventType::Start, 0, 0, pad.x, pad.y);
  set_state(ScoutState::Takeoff);
}

Scout::Leg Scout::watch_leg() const {
  // 불이 난 층들의 가운데 높이에서 건물을 본다. 불이 없으면 건물 가운데 높이.
  double z = 0.5 * cfg_.floors * cfg_.floor_height;
  if (!final_floors_.empty()) {
    double sum = 0.0;
    for (int f : final_floors_) sum += (f - 0.5) * cfg_.floor_height;
    z = sum / static_cast<double>(final_floors_.size());
  }
  z = std::max(z, cfg_.low + 2.0);
  return {cfg_.size_x / 2, -cfg_.watch_distance, z, cfg_.transit_speed, ScoutState::Watch, 0.0};
}

Sighting* Scout::associate(const ScoutDetection& d) {
  // 추적 번호가 붙은 사람은 번호로 짝짓는다: 걸어 다니는 사람을 다른 자리, 다른 층에서 다시 보아도 한 사람이다
  const bool tracked = d.kind == Kind::Person && d.track > 0;
  if (tracked) {
    for (Sighting& s : sightings_) {
      if (s.kind == Kind::Person && s.track == d.track) return &s;
    }
  }
  Sighting* best = nullptr;
  double best_d = 1e9;
  for (Sighting& s : sightings_) {
    if (s.kind != d.kind || s.outside != d.outside) continue;
    if (tracked && s.track > 0) continue;
    double dd, radius;
    if (d.outside) {                       // 창밖 연기: 외벽을 따라 가로 자리만 본다
      dd = std::abs(s.x - d.x);
      radius = cfg_.plume_merge;
    } else {
      if (s.floor != d.floor) continue;
      dd = std::hypot(s.x - d.x, s.y - d.y);
      radius = d.kind == Kind::Fire ? std::max(cfg_.fire_merge, 1.2 * std::max(s.size, d.size))
               : d.kind == Kind::Person ? cfg_.person_merge : cfg_.smoke_merge;
    }
    if (dd < radius && dd < best_d) {
      best_d = dd;
      best = &s;
    }
  }
  return best;
}

void Scout::confirm(Sighting& s) {
  s.confirmed = true;
  emit(seen_event(s), s.floor, s.id, s.x, s.y);
  if (final_ || s.outside || s.kind == Kind::Person) return;
  if (std::find(fire_floors_.begin(), fire_floors_.end(), s.floor) == fire_floors_.end()) {
    fire_floors_.push_back(s.floor);
    emit(ScoutEventType::FireFloor, s.floor, s.id, s.x, s.y);
  }
}

void Scout::absorb(const ScoutInput& in) {
  for (int i = 0; i < in.n_det; ++i) {
    const ScoutDetection& d = in.det[i];
    if (!d.outside && d.floor <= 0) continue;           // 층을 모르는 실내의 것은 쓸 데가 없다
    Sighting* s = associate(d);
    if (s == nullptr) {
      Sighting n;
      n.id = next_id_++;
      n.kind = d.kind;
      n.outside = d.outside;
      n.floor = d.outside ? 0 : d.floor;
      n.x = d.x, n.y = d.y, n.z = d.z, n.size = d.size;
      n.track = d.kind == Kind::Person ? d.track : 0;
      n.first_seen = now_;
      sightings_.push_back(n);
      s = &sightings_.back();
    } else if (s->track > 0 && s->track == d.track) {
      s->x = d.x, s->y = d.y, s->z = d.z;               // 걸어 다닐 수 있다: 마지막으로 본 자리와 층
      s->floor = d.floor;
      s->size = std::max(s->size, d.size);
    } else {
      if (s->kind == Kind::Person && s->track == 0) s->track = d.track;
      // 크게 보일수록 온전히 본 것이다: 지금까지 가장 온전한 모습이면 크게 믿는다 (임무 쪽 Mission::absorb 와 같다)
      const double q = s->size > 1e-6 ? std::min(d.size / s->size, 1.0) : 1.0;
      double w = q * q / std::min(s->frames + 1, 10);
      if (d.size > s->size) w = std::max(w, 0.5);
      s->x += (d.x - s->x) * w;
      s->y += (d.y - s->y) * w;
      if (!d.outside) s->z += (d.z - s->z) * w;
      s->size = std::max(s->size, d.size);
    }
    s->last_seen = now_;
    ++s->frames;
    if (d.outside && d.floor > 0) {
      // 새어 나오는 층: 두 번 이상 그 층으로 보인 것 가운데 가장 낮은 층 (위에서 내려다보면 아래쪽이 가려 높게 보인다)
      if (++s->floor_frames[d.floor] >= 2 && (s->floor == 0 || d.floor < s->floor)) {
        s->floor = d.floor;
        s->z = d.z;
      }
    }
    if (!s->confirmed && s->frames >= cfg_.confirm && (!s->outside || s->floor > 0)) confirm(*s);
  }
}

std::vector<int> Scout::live_fire_floors() const {
  std::vector<int> out;
  for (const Sighting& s : sightings_) {
    if (!s.confirmed || s.outside || s.kind == Kind::Person) continue;
    if (std::find(out.begin(), out.end(), s.floor) == out.end()) out.push_back(s.floor);
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::vector<int> Scout::fire_floors() const { return final_ ? final_floors_ : live_fire_floors(); }

std::vector<FloorSummary> Scout::summary() const {
  std::map<int, FloorSummary> by_floor;
  for (const Sighting& s : sightings_) {
    if (!s.confirmed) continue;
    FloorSummary& f = by_floor[s.floor];
    f.floor = s.floor;
    if (s.outside) ++f.plumes;
    else if (s.kind == Kind::Fire) ++f.fires;
    else if (s.kind == Kind::Person) ++f.people;
    else ++f.smokes;
  }
  std::vector<FloorSummary> out;
  for (const auto& kv : by_floor) out.push_back(kv.second);
  return out;
}

ScoutOutput Scout::step(const ScoutInput& in) {
  now_ = in.time;
  ScoutOutput out;
  out.yaw = kPi / 2;                                     // 남쪽 외벽을 마주 본다 (+y 쪽)
  out.state = state_;
  if (state_ == ScoutState::Idle) {
    out.x = in.x, out.y = in.y, out.z = in.z;
    return out;
  }
  if (in.det_fresh && state_ != ScoutState::Takeoff) absorb(in);

  if (state_ != ScoutState::Watch) {
    const Leg& l = legs_[static_cast<std::size_t>(leg_)];
    if (dist3(in.x, in.y, in.z, l.x, l.y, l.z) < cfg_.reach) {
      if (hold_until_ < 0.0) hold_until_ = now_ + l.hold;
      if (now_ >= hold_until_) {
        hold_until_ = -1.0;
        const double px = leg_ > 0 ? legs_[leg_ - 1].x : pad_.x, py = leg_ > 0 ? legs_[leg_ - 1].y : pad_.y;
        const double pz = leg_ > 0 ? legs_[leg_ - 1].z : 0.0;
        path_done_ += dist3(px, py, pz, l.x, l.y, l.z);
        ++leg_;
        if (leg_ >= static_cast<int>(legs_.size())) {    // 정찰 끝: 화재 층을 굳히고 지켜보는 자리로
          final_floors_ = live_fire_floors();
          final_ = true;
          emit(ScoutEventType::ScanDone, static_cast<int>(final_floors_.size()), 0, in.x, in.y);
          set_state(ScoutState::Watch);
        } else {
          set_state(legs_[static_cast<std::size_t>(leg_)].state);
        }
      }
    }
  }

  const Leg goal = state_ == ScoutState::Watch ? watch_leg() : legs_[static_cast<std::size_t>(leg_)];
  out.x = goal.x, out.y = goal.y, out.z = goal.z;
  out.speed = goal.speed;
  out.state = state_;
  out.leg = leg_;
  if (state_ == ScoutState::Watch) {
    out.progress = 1.0;
  } else {
    const double px = leg_ > 0 ? legs_[leg_ - 1].x : pad_.x, py = leg_ > 0 ? legs_[leg_ - 1].y : pad_.y;
    const double pz = leg_ > 0 ? legs_[leg_ - 1].z : 0.0;
    const double len = dist3(px, py, pz, goal.x, goal.y, goal.z);
    const double left = std::min(dist3(in.x, in.y, in.z, goal.x, goal.y, goal.z), len);
    out.progress = clamp((path_done_ + len - left) / std::max(path_total_, 1e-6), 0.0, 1.0);
  }
  return out;
}

}  // namespace hotdog
