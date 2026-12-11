#include "hotdog/mission.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace hotdog {

namespace {

constexpr double kViewpointReach = 0.30;
constexpr double kStairFootReach = 0.15;
constexpr double kStairReach = 0.25;       // 계단 경로의 점에 닿았다고 보는 거리 (m)
constexpr double kStandReach = 0.25;

double association_radius(Kind kind) {
  switch (kind) {
    case Kind::Fire: return 1.0;
    case Kind::Person: return 2.0;          // 누운 사람은 일부만 보이면 중심 어림이 1 m 가까이 어긋난다
    default: return 3.5;                    // 연기는 넓게 퍼져 있고 일부만 보여서 중심 어림이 크게 흔들린다
  }
}

// 같은 불로 볼 거리. 큰불은 불꽃이 넓게 퍼져 있어서, 일부만 보이면 중심 어림이 불 크기만큼 어긋난다
double fire_radius(double size_a, double size_b) {
  return std::max(association_radius(Kind::Fire), 1.2 * std::max(size_a, size_b));
}

EventType found_event(Kind kind) {
  switch (kind) {
    case Kind::Fire: return EventType::FireFound;
    case Kind::Person: return EventType::PersonFound;
    default: return EventType::SmokeFound;
  }
}

}  // namespace

Mission::Mission(const MissionConfig& cfg) : cfg_(cfg) { plan_.radius = cfg.robot_radius; }

void Mission::set_floor_map(int floor, GridMap map) { floors_[floor].map = std::move(map); }

void Mission::set_viewpoints(int floor, const std::vector<Viewpoint>& points) {
  FloorData& fd = floors_[floor];
  fd.vps = points;
  fd.order.clear();
  for (int i = 0; i < static_cast<int>(points.size()); ++i) fd.order.push_back(i);
  fd.ordered = false;
}

void Mission::set_stairs(Vec2 a_foot, Vec2 a_top, Vec2 b_top, Vec2 b_foot) {
  a_foot_ = a_foot;
  a_top_ = a_top;
  b_top_ = b_top;
  b_foot_ = b_foot;
}

void Mission::set_stair_zone(Vec2 lo, Vec2 hi) {
  zone_lo_ = lo;
  zone_hi_ = hi;
  have_zone_ = true;
}

void Mission::set_targets(std::vector<int> floors) {
  std::sort(floors.begin(), floors.end());
  floors.erase(std::unique(floors.begin(), floors.end()), floors.end());
  targets_ = std::move(floors);
}

bool Mission::in_stair_zone(Vec2 p) const {
  return have_zone_ && p.x >= zone_lo_.x && p.x <= zone_hi_.x && p.y >= zone_lo_.y && p.y <= zone_hi_.y;
}

bool Mission::is_target(int floor) const {
  return std::find(plan_floors_.begin(), plan_floors_.end(), floor) != plan_floors_.end();
}

int Mission::last_target() const { return plan_floors_.empty() ? 0 : plan_floors_.back(); }

const GridMap* Mission::map(int floor) const {
  auto it = floors_.find(floor);
  return it == floors_.end() ? nullptr : &it->second.map;
}

std::vector<Viewpoint> Mission::viewpoints(int floor) const {
  std::vector<Viewpoint> out;
  auto it = floors_.find(floor);
  if (it == floors_.end()) return out;
  for (int i : it->second.order) out.push_back(it->second.vps[i]);
  for (const Viewpoint& v : it->second.vps) {            // 갈 수 없어 순서에서 빠진 곳
    if (it->second.ordered && v.state == 2 &&
        std::none_of(out.begin(), out.end(), [&](const Viewpoint& o) { return dist(o.pos, v.pos) < 1e-9; })) {
      out.push_back(v);
    }
  }
  return out;
}

bool Mission::poll_event(Event& out) {
  if (events_.empty()) return false;
  out = events_.front();
  events_.pop_front();
  return true;
}

void Mission::emit(EventType type, int floor, int id, Vec2 at) {
  events_.push_back({type, floor, id, at.x, at.y, now_});
  if (events_.size() > 1000) events_.pop_front();
}

double Mission::aim_tilt(double d, double dz, double water_speed) {
  constexpr double g = 9.81;
  d = std::max(d, 0.05);
  if (water_speed > 0.0) {
    // 포물선의 낮은 쪽 풀이: tan(올림각) = (v^2 - sqrt(v^4 - g (g d^2 + 2 dz v^2))) / (g d)
    const double v2 = water_speed * water_speed;
    const double disc = v2 * v2 - g * (g * d * d + 2.0 * dz * v2);
    if (disc >= 0.0) return -std::atan((v2 - std::sqrt(disc)) / (g * d));
    return -kPi / 4.0;                                   // 닿지 않는 거리: 가장 멀리 가는 각도
  }
  return -std::atan2(dz, d);
}

// --- 시작과 끝 -----------------------------------------------------------------

void Mission::start(int floor, Vec2 pos, double time) {
  now_ = time;
  pos_ = pos;
  floor_ = floor;
  objects_.clear();
  events_.clear();
  target_ = -1;
  recover_count_ = 0;
  stairs_pause_until_ = 0.0;           // 시뮬레이터가 다시 떠서 시간이 0 으로 돌아와도 서 있지 않게
  paused_ = false;
  for (auto& [f, fd] : floors_) {
    (void)f;
    fd.done_emitted = false;
    fd.ordered = false;
    for (Viewpoint& v : fd.vps) v.state = 0;
  }
  plan_floors_.clear();
  if (targets_.empty()) {
    for (int f = floor_; f <= cfg_.top_floor; ++f) plan_floors_.push_back(f);
  } else {
    for (int f : targets_) {
      if (f >= floor_ && f <= cfg_.floors) plan_floors_.push_back(f);
    }
  }
  emit(EventType::MissionStart, floor_, 0, pos_);
  enter_floor();
}

void Mission::set_paused(bool paused) {
  if (paused_ && !paused) {
    replan_ = true;                      // 그동안 다른 곳으로 옮겨졌을 수 있다
    stuck_t0_ = now_;
  }
  paused_ = paused;
}

void Mission::fail() {
  emit(EventType::Failed, floor_, 0, pos_);
  state_ = State::Failed;
  follower_.clear();
}

bool Mission::on_stairs() const {
  return (state_ == State::Stairs || state_ == State::Return) && phase_ == kOnStairs;
}

// --- 인식 결과 받기 --------------------------------------------------------------

Object* Mission::find(int id) {
  for (Object& o : objects_) {
    if (o.id == id) return &o;
  }
  return nullptr;
}

Object* Mission::associate(const Detection& d) {
  Object* best = nullptr;
  double best_d = 1e9;
  for (Object& o : objects_) {
    if (o.kind != d.kind || o.floor != floor_) continue;
    const double radius = d.kind == Kind::Fire ? fire_radius(o.size, d.size) : association_radius(d.kind);
    const double dd = dist(o.pos, {d.x, d.y});
    if (dd < radius && dd < best_d) {
      best_d = dd;
      best = &o;
    }
  }
  return best;
}

// 큰불을 문틈이나 가구 너머로 양쪽에서 일부씩만 보면 중심 어림이 불 지름만큼 떨어져서 둘로 세게 된다.
// 더 온전히 보여 크기와 위치 어림이 다듬어지고 나서 서로 같은 불로 볼 거리 안에 들어오면 하나로 합친다.
// 남는 쪽은 지금 끄고 있는 것, 아니면 타고 있다고 아는 것(그다음은 껐다고 아는 것: 다시 보이면 되살아난다),
// 아니면 먼저 본 것이다. 그래서 합치고도 하던 일이 이어지고, 헛짚은 쪽에서 포기한 기록은 남지 않는다.
void Mission::merge_fires(int id) {
  for (bool again = true; again;) {
    again = false;
    Object* a = find(id);
    if (a == nullptr || a->kind != Kind::Fire) return;
    for (Object& b : objects_) {
      if (b.id == a->id || b.kind != Kind::Fire || b.floor != a->floor || b.stairs != a->stairs) continue;
      if (dist(a->pos, b.pos) >= fire_radius(a->size, b.size)) continue;
      auto rank = [&](const Object& o) {
        const int alive = o.status == Status::Active ? 2 : o.status == Status::Extinguished ? 1 : 0;
        return std::make_tuple(o.id == target_, alive, -o.id);
      };
      Object& keep = rank(*a) >= rank(b) ? *a : b;
      Object& drop = &keep == a ? b : *a;
      if (drop.size > keep.size) {                       // 더 온전히 본 쪽의 위치와 크기를 믿는다
        keep.pos = drop.pos;
        keep.z = drop.z;
        keep.size = drop.size;
      }
      keep.hits = std::max(keep.hits, drop.hits);
      keep.first_seen = std::min(keep.first_seen, drop.first_seen);
      keep.last_seen = std::max(keep.last_seen, drop.last_seen);
      clear_keepout(drop);
      if (keep.status != Status::Extinguished) set_keepout(keep);
      emit(EventType::FireMerged, drop.floor, drop.id, keep.pos);
      const int gone = drop.id;
      id = keep.id;
      objects_.erase(std::remove_if(objects_.begin(), objects_.end(), [gone](const Object& o) { return o.id == gone; }),
                     objects_.end());
      again = true;                                      // 목록이 바뀌었으니 처음부터 다시 본다
      break;
    }
  }
}

void Mission::set_keepout(Object& o) {
  if (o.kind == Kind::Smoke || o.stairs) return;         // 계단실은 지도에서 이미 막힌 곳이다
  GridMap& map = floors_[o.floor].map;
  if (!map.valid()) return;
  if (o.keepout >= 0) map.remove_keepout(o.keepout);
  const double margin = o.kind == Kind::Fire ? cfg_.fire_margin : cfg_.person_margin;
  o.keepout = map.add_keepout(o.pos, o.size + margin);
  o.keepout_pos = o.pos;
  o.keepout_size = o.size;
  replan_ = true;
}

void Mission::clear_keepout(Object& o) {
  if (o.keepout < 0) return;
  floors_[o.floor].map.remove_keepout(o.keepout);
  o.keepout = -1;
  replan_ = true;
}

void Mission::absorb(const Input& in) {
  for (int i = 0; i < in.n_det; ++i) {
    const Detection& d = in.det[i];
    Object* o = associate(d);
    if (o == nullptr) {
      Object n;
      n.id = next_id_++;
      n.kind = d.kind;
      n.floor = floor_;
      n.pos = {d.x, d.y};
      n.z = d.z;
      n.size = d.size;
      n.stairs = in_stair_zone(n.pos);
      n.first_seen = n.last_seen = now_;
      n.hits = 1;
      set_keepout(n);
      objects_.push_back(n);
      emit(found_event(d.kind), floor_, n.id, n.pos);
      continue;
    }
    const int id = o->id;
    o->last_seen = now_;
    o->hits = std::min(o->hits + 1, 10);                 // 처음 몇 번은 평균을 내며 위치를 다듬는다
    // 크게 보일수록 온전히 본 것이다. 지금까지 가장 온전한 모습이면 크게 믿고, 일부만 보인 것은 조금만 믿는다.
    const double q = o->size > 1e-6 ? std::min(d.size / o->size, 1.0) : 1.0;
    double w = q * q / o->hits;
    if (d.size > o->size) w = std::max(w, 0.5);
    o->pos = o->pos + (Vec2{d.x, d.y} - o->pos) * w;
    o->z += (d.z - o->z) * w;
    o->size = std::max(o->size, d.size);
    if (o->kind == Kind::Fire && o->status == Status::Extinguished) {
      if (++o->reseen >= 3) {                            // 꺼졌다고 본 불이 다시 보인다
        o->status = Status::Active;
        o->reseen = 0;
        o->tries = 0;
        set_keepout(*o);
        emit(EventType::Reignite, o->floor, o->id, o->pos);
      }
    } else if (o->keepout >= 0 && (dist(o->pos, o->keepout_pos) > 0.25 || o->size > o->keepout_size + 0.1)) {
      set_keepout(*o);                                   // 더 잘 보여서 위치나 크기 어림이 달라졌다
    }
    if (d.kind == Kind::Fire) merge_fires(id);           // o 는 이 뒤로 쓰지 않는다 (목록에서 빠질 수 있다)
  }
}

Object* Mission::pick_fire() {
  Object* best = nullptr;
  for (Object& o : objects_) {
    if (o.kind != Kind::Fire || o.floor != floor_ || o.status != Status::Active || o.stairs) continue;
    if (best == nullptr || dist(o.pos, pos_) < dist(best->pos, pos_)) best = &o;
  }
  return best;
}

// 계단의 불은 다가갈 수 없으므로(계단실은 지도에서 막힌 곳) 계단 앞에서 올려다볼 때만 고른다.
Object* Mission::pick_stair_fire() {
  for (Object& o : objects_) {
    if (o.kind == Kind::Fire && o.floor == floor_ && o.status == Status::Active && o.stairs) return &o;
  }
  return nullptr;
}

// --- 걷기 ----------------------------------------------------------------------

bool Mission::go_to(Vec2 goal, double reach) {
  const GridMap& map = floors_[floor_].map;
  std::vector<Vec2> path;
  if (!plan(map, pos_, goal, plan_, path)) return false;
  FollowParams fp;
  fp.speed = cfg_.walk_speed;
  fp.reach = reach;
  follower_.set_path(std::move(path), fp);
  goal_ = goal;
  stuck_pos_ = pos_;
  stuck_yaw_ = yaw_;
  stuck_t0_ = now_;
  return true;
}

void Mission::enter_floor() {
  if (!is_target(floor_)) {              // 지나가는 층: 수색하지 않고 바로 계단으로 간다
    state_ = State::Stairs;
    phase_ = kNavFoot;
    have_goal_ = false;
    replan_ = false;
    recover_count_ = 0;
    return;
  }
  FloorData& fd = floors_[floor_];
  std::vector<Vec2> pts;
  for (const Viewpoint& v : fd.vps) pts.push_back(v.pos);
  const Vec2 end = a_foot_;              // 수색을 마치면 계단 앞으로 가서 계단을 올려다본다
  std::vector<int> unreachable;
  fd.order = visit_order(fd.map, pos_, end, pts, plan_, &unreachable);
  fd.ordered = true;
  emit(EventType::FloorStart, floor_, 0, pos_);
  for (int i : unreachable) {
    fd.vps[i].state = 2;
    emit(EventType::ViewpointSkipped, floor_, i, fd.vps[i].pos);
  }
  state_ = State::Search;
  have_goal_ = false;
  replan_ = false;
  recover_count_ = 0;
}

void Mission::finish_floor() {
  FloorData& fd = floors_[floor_];
  if (is_target(floor_) && !fd.done_emitted) {
    emit(EventType::FloorDone, floor_, 0, pos_);
    fd.done_emitted = true;
  }
  have_goal_ = false;
  state_ = State::Stairs;                // 더 올라갈 층이 없어도 계단 앞에서 위쪽 계단을 살핀다 (leave_floor)
  phase_ = kNavFoot;
}

// 계단 앞에서 위쪽 계단을 다 살폈다: 갈 층이 남았으면 올라가고, 없으면 돌아간다.
void Mission::leave_floor() {
  have_goal_ = false;
  if (floor_ < last_target()) {
    FollowParams fp;
    fp.waypoints = true;
    fp.speed = cfg_.stair_speed;
    fp.reach = kStairReach;
    follower_.set_path({a_foot_, a_top_, b_top_, b_foot_}, fp);
    phase_ = kOnStairs;
    stairs_t0_ = now_;
    stuck_pos_ = pos_;
    stuck_yaw_ = yaw_;
    stuck_t0_ = now_;
    emit(EventType::StairsStart, floor_, 0, pos_);
    return;
  }
  if (cfg_.return_home) {
    begin_return();
  } else {
    emit(EventType::MissionDone, floor_, 0, pos_);
    state_ = State::Done;
    follower_.clear();
  }
}

void Mission::begin_stair_look() {
  state_ = State::Stairs;
  phase_ = kStairLook;
  have_goal_ = false;
  look_frames_ = 0;
  look_t0_ = now_;
  follower_.clear();
}

void Mission::skip_viewpoint() {
  FloorData& fd = floors_[floor_];
  if (vp_ >= 0 && vp_ < static_cast<int>(fd.vps.size())) {
    fd.vps[vp_].state = 2;
    emit(EventType::ViewpointSkipped, floor_, vp_, fd.vps[vp_].pos);
  }
  have_goal_ = false;
  recover_count_ = 0;
}

Command Mission::do_search() {
  FloorData& fd = floors_[floor_];
  if (Object* fire = pick_fire()) {
    begin_approach(*fire);
    return {};
  }
  if (!is_target(floor_)) {              // 지나가는 층에서 우연히 본 불을 끄고 난 뒤: 수색은 하지 않고 계단으로
    finish_floor();
    return {};
  }
  if (!have_goal_) {
    vp_ = -1;
    for (int i : fd.order) {
      if (fd.vps[i].state == 0) {
        vp_ = i;
        break;
      }
    }
    if (vp_ < 0) {
      finish_floor();
      return {};
    }
    if (!go_to(fd.vps[vp_].pos, kViewpointReach)) {
      skip_viewpoint();
      return {};
    }
    have_goal_ = true;
    replan_ = false;
  } else if (replan_) {
    replan_ = false;
    if (!go_to(fd.vps[vp_].pos, kViewpointReach)) {
      skip_viewpoint();
      return {};
    }
  }
  const Command cmd = follower_.update(pos_, yaw_);
  if (follower_.done()) {
    have_goal_ = false;
    recover_count_ = 0;
    if (fd.vps[vp_].scan) {
      begin_scan();
    } else {
      fd.vps[vp_].state = 1;
    }
    return {};
  }
  return cmd;
}

void Mission::begin_scan() {
  state_ = State::Scan;
  scan_accum_ = 0.0;
  scan_prev_yaw_ = yaw_;
  scan_t0_ = now_;
}

Command Mission::do_scan() {
  if (Object* fire = pick_fire()) {       // 둘러보다 불을 보면 먼저 끈다. 끄고 나서 이 자리로 돌아와 다시 둘러본다
    begin_approach(*fire);
    return {};
  }
  scan_accum_ += std::fabs(wrap(yaw_ - scan_prev_yaw_));
  scan_prev_yaw_ = yaw_;
  if (scan_accum_ >= cfg_.scan_angle || now_ - scan_t0_ > 3.0 * cfg_.scan_angle / cfg_.turn_rate + 5.0) {
    floors_[floor_].vps[vp_].state = 1;
    state_ = State::Search;
    have_goal_ = false;
    return {};
  }
  Command cmd;
  cmd.wz = cfg_.turn_rate;
  return cmd;
}

// --- 불 끄기 -------------------------------------------------------------------

bool Mission::pick_standoff(const Object& fire, Vec2& out) const {
  const GridMap& map = floors_.at(floor_).map;
  const Flood fl = flood(map, pos_, plan_);
  if (fl.start < 0) return false;
  double best = 1e18;
  bool found = false;
  const double radii[] = {0.0, 0.4, -0.4, 0.8, -0.7};
  for (double dr : radii) {
    const double r = cfg_.standoff + dr;
    if (r < fire.size + cfg_.fire_margin + cfg_.robot_radius + 0.1) continue;
    for (int k = 0; k < 24; ++k) {
      const double a = k * (2.0 * kPi / 24.0);
      const Vec2 p = fire.pos + Vec2{std::cos(a), std::sin(a)} * r;
      int ix, iy;
      if (!map.to_cell(p, ix, iy)) continue;
      const int idx = map.index(ix, iy);
      if (!fl.reached(idx)) continue;
      if (!map.sight(p, fire.pos, fire.size + 0.15)) continue;
      double score = fl.cost[idx] + 2.0 * std::fabs(dr);
      if (!map.open(p, fire.pos, fire.size + 0.15)) score += 6.0;  // 낮은 가구 너머로는 불 밑동이 가린다
      if (avoid_ && dist(p, avoid_pos_) < 1.0) score += 50.0;     // 방금 불이 안 보였던 자리는 피한다
      if (score < best) {
        best = score;
        out = p;
        found = true;
      }
    }
  }
  return found;
}

void Mission::begin_approach(Object& fire) {
  target_ = fire.id;
  Vec2 stand;
  if (!pick_standoff(fire, stand) || !go_to(stand, kStandReach)) {
    give_up(fire);
    return;
  }
  state_ = State::Approach;
  have_goal_ = true;
  replan_ = false;
}

Command Mission::do_approach() {
  Object* fire = find(target_);
  if (fire == nullptr || fire->status != Status::Active) {
    state_ = State::Search;
    have_goal_ = false;
    return {};
  }
  if (replan_) {
    replan_ = false;
    Vec2 stand;
    if (!pick_standoff(*fire, stand) || !go_to(stand, kStandReach)) {
      give_up(*fire);
      return {};
    }
  }
  const Command cmd = follower_.update(pos_, yaw_);
  if (follower_.done()) {
    begin_extinguish(*fire);
    return {};
  }
  return cmd;
}

void Mission::begin_extinguish(Object& fire) {
  state_ = State::Extinguish;
  ext_t0_ = now_;
  ext_seen_ = false;
  ext_stairs_ = fire.stairs;
  ext_missing_ = 0;
  recover_count_ = 0;
  follower_.clear();
  emit(EventType::ExtinguishStart, fire.floor, fire.id, fire.pos);
}

Command Mission::do_extinguish(const Input& in, Output& out) {
  Object* fire = find(target_);
  if (fire == nullptr || fire->status != Status::Active) {
    if (ext_stairs_) {
      begin_stair_look();
    } else {
      state_ = State::Search;
      have_goal_ = false;
    }
    return {};
  }
  const Vec2 d = fire->pos - pos_;
  const double err = wrap(std::atan2(d.y, d.x) - yaw_);
  Command cmd;
  cmd.wz = clamp(2.0 * err, -cfg_.turn_rate, cfg_.turn_rate);
  // 포탑은 몸통 중심보다 앞에 있고 노즐은 포신 끝에 있다. 물은 노즐에서 떠나므로 거기서부터의 거리와 높이로 겨눈다.
  const Vec2 pivot = pos_ + Vec2{std::cos(yaw_), std::sin(yaw_)} * cfg_.cannon_forward;
  const Vec2 dp = fire->pos - pivot;
  const double dz = fire->z - (z_ + cfg_.nozzle_height);
  double tilt = 0.0;
  for (int i = 0; i < 3; ++i) {                          // 포신을 들면 노즐도 따라 움직이므로 몇 번 되풀이한다
    tilt = aim_tilt(norm(dp) - cfg_.barrel_length * std::cos(tilt), dz + cfg_.barrel_length * std::sin(tilt),
                    cfg_.water_speed);
  }
  out.pan = clamp(wrap(std::atan2(dp.y, dp.x) - yaw_), -2.5, 2.5);   // 몸이 다 돌기 전에 포신이 먼저 향한다
  out.tilt = clamp(tilt, -1.0, 0.5);
  out.spray = std::fabs(err) < 0.35;

  if (in.det_fresh) {
    if (fire->last_seen >= now_ - 1e-6) {
      ext_seen_ = true;
      ext_missing_ = 0;
    } else if (std::fabs(err) < 0.3) {
      ++ext_missing_;
    }
  }
  if (ext_seen_ && ext_missing_ >= 3 && now_ - fire->last_seen >= cfg_.fire_gone_time) {
    fire_out(*fire);
    return {};
  }
  if (!ext_seen_ && now_ - ext_t0_ > cfg_.acquire_time) {
    // 이 자리에서는 불이 보이지 않는다: 다른 자리를 찾는다
    if (fire->stairs || ++fire->tries >= 3) {
      give_up(*fire);
    } else {
      avoid_ = true;
      avoid_pos_ = pos_;
      begin_approach(*fire);
      avoid_ = false;
    }
    return {};
  }
  if (now_ - ext_t0_ > cfg_.extinguish_timeout) {
    give_up(*fire);
    return {};
  }
  return cmd;
}

void Mission::fire_out(Object& fire) {
  fire.status = Status::Extinguished;
  fire.reseen = 0;
  clear_keepout(fire);
  emit(EventType::FireOut, fire.floor, fire.id, fire.pos);
  target_ = -1;
  if (fire.stairs) {                     // 계단 앞에서 껐다: 다시 올려다보고(다른 불이 더 있는지) 올라간다
    begin_stair_look();
    return;
  }
  state_ = State::Search;
  have_goal_ = false;
}

void Mission::give_up(Object& fire) {
  fire.status = Status::GaveUp;                          // 접근 금지 구역은 그대로 둔다
  emit(EventType::FireGiveUp, fire.floor, fire.id, fire.pos);
  target_ = -1;
  if (fire.stairs) {                     // 계단의 불을 끄지 못했다: 임무를 멈추지 않고 그대로 지나간다
    begin_stair_look();
    return;
  }
  state_ = State::Search;
  have_goal_ = false;
}

// --- 계단과 복귀 ----------------------------------------------------------------

Command Mission::do_stairs() {
  if (phase_ == kNavFoot) {
    if (Object* fire = pick_fire()) {
      begin_approach(*fire);
      return {};
    }
    if (!have_goal_ || replan_) {
      replan_ = false;
      if (!go_to(a_foot_, kStairFootReach)) {
        fail();
        return {};
      }
      have_goal_ = true;
    }
    const Command cmd = follower_.update(pos_, yaw_);
    if (follower_.done()) begin_stair_look();
    return cmd;
  }
  if (phase_ == kStairLook) {
    // 계단 앞에서 오르는 쪽을 바라보고 선다. 계단참에 불이 보이면 여기서 물을 쏘아 끄고, 없으면 올라간다.
    if (Object* fire = pick_stair_fire()) {
      target_ = fire->id;
      begin_extinguish(*fire);
      return {};
    }
    const Vec2 d = a_top_ - pos_;
    const double err = wrap(std::atan2(d.y, d.x) - yaw_);
    if (std::fabs(err) < 0.15 && look_frames_ >= cfg_.stair_look_frames) {
      leave_floor();
      return {};
    }
    if (now_ - look_t0_ > cfg_.stair_look_time) {
      leave_floor();
      return {};
    }
    Command cmd;
    cmd.wz = clamp(2.0 * err, -cfg_.turn_rate, cfg_.turn_rate);
    return cmd;
  }
  const Command cmd = stairs_command();
  if (follower_.done()) {
    floor_ += 1;
    emit(EventType::StairsDone, floor_, 0, pos_);
    enter_floor();
    return {};
  }
  if (now_ - stairs_t0_ > cfg_.stairs_timeout) fail();
  return cmd;
}

void Mission::begin_return() {
  emit(EventType::ReturnStart, floor_, 0, pos_);
  state_ = State::Return;
  have_goal_ = false;
  phase_ = floor_ > 1 ? kNavFoot : kNavHome;
}

Command Mission::do_return() {
  if (phase_ == kNavFoot) {
    if (!have_goal_ || replan_) {
      replan_ = false;
      if (!go_to(b_foot_, kStairFootReach)) {
        fail();
        return {};
      }
      have_goal_ = true;
    }
    const Command cmd = follower_.update(pos_, yaw_);
    if (follower_.done()) {
      std::vector<Vec2> route;
      for (int f = floor_; f > 1; --f) {
        route.insert(route.end(), {b_foot_, b_top_, a_top_, a_foot_});
      }
      FollowParams fp;
      fp.waypoints = true;
      fp.speed = cfg_.stair_speed;
      fp.reach = kStairReach;
      follower_.set_path(std::move(route), fp);
      phase_ = kOnStairs;
      have_goal_ = false;
      stairs_from_ = floor_;
      stairs_t0_ = now_;
      emit(EventType::StairsStart, floor_, 0, pos_);
    }
    return cmd;
  }
  if (phase_ == kOnStairs) {
    const Command cmd = stairs_command();
    const int arrived = follower_.done() ? 1 : std::max(1, stairs_from_ - follower_.index() / 4);
    while (floor_ > arrived) {
      floor_ -= 1;
      emit(EventType::StairsDone, floor_, 0, pos_);
      stairs_t0_ = now_;
    }
    if (follower_.done()) {
      phase_ = kNavHome;
      have_goal_ = false;
      return {};
    }
    if (now_ - stairs_t0_ > cfg_.stairs_timeout) fail();
    return cmd;
  }
  if (!have_goal_ || replan_) {
    replan_ = false;
    if (!go_to(home_, kViewpointReach)) {
      fail();
      return {};
    }
    have_goal_ = true;
  }
  const Command cmd = follower_.update(pos_, yaw_);
  if (follower_.done()) {
    emit(EventType::MissionDone, floor_, 0, pos_);
    state_ = State::Done;
    follower_.clear();
    return {};
  }
  return cmd;
}

// --- 계단 위에서 굳었을 때 ---------------------------------------------------------
//
// 걸음 정책은 드물게 계단 위에서 한 자세로 굳는다 (세 발로 균형을 잡고 선 채 같은 관절 목표만 낸다). 같은 명령으로는
// 풀리지 않고 물러나라는 명령도 듣지 않는다. 잠깐 서라고 하면 기본 자세로 돌아오고, 다시 걸으라고 하면 걸음을 새로
// 시작한다. 그래서 계단에서는 물러나지 않고 잠깐 섰다가 같은 길을 이어 간다. 그래도 안 되면 계단 시간 한도가 끝낸다.

namespace {
constexpr double kStairsPause = 1.0;      // 굳었을 때 서 있는 시간 (s)
}

Command Mission::stairs_command() {
  if (now_ < stairs_pause_until_) return {};
  const Command cmd = follower_.update(pos_, yaw_);
  if (!stalled(cmd)) return cmd;
  emit(EventType::StairsStall, floor_, 0, pos_);
  stairs_pause_until_ = now_ + kStairsPause;
  stuck_t0_ = stairs_pause_until_;
  return {};
}

// --- 묶였을 때 ------------------------------------------------------------------

// 움직이라는 명령인데 stuck_time 넘게 제자리인가. 움직였거나 서 있으라는 명령이면 기준 자리를 새로 잡는다.
bool Mission::stalled(const Command& cmd) {
  const bool moving = std::fabs(cmd.vx) > 0.05 || std::fabs(cmd.vy) > 0.05 || std::fabs(cmd.wz) > 0.1;
  if (!moving || dist(pos_, stuck_pos_) > 0.15 || std::fabs(wrap(yaw_ - stuck_yaw_)) > 0.3) {
    stuck_pos_ = pos_;
    stuck_yaw_ = yaw_;
    stuck_t0_ = now_;
    return false;
  }
  return now_ - stuck_t0_ > cfg_.stuck_time;
}

void Mission::check_stuck(const Command& cmd) {
  if (stalled(cmd)) begin_recover();
}

void Mission::begin_recover() {
  emit(EventType::Stuck, floor_, 0, pos_);
  if (++recover_count_ > 3) {
    // 같은 목표에서 여러 번 묶였다: 그 목표를 버린다
    recover_count_ = 0;
    if (state_ == State::Search) {
      skip_viewpoint();
    } else if (state_ == State::Approach) {
      if (Object* fire = find(target_)) give_up(*fire);
    } else {
      fail();
    }
    return;
  }
  resume_ = state_;
  state_ = State::Recover;
  recover_until_ = now_ + 1.5;
}

Command Mission::do_recover() {
  if (now_ >= recover_until_) {
    state_ = resume_;
    replan_ = true;
    stuck_pos_ = pos_;
    stuck_yaw_ = yaw_;
    stuck_t0_ = now_;
    return {};
  }
  Command cmd;
  cmd.vx = -0.25;
  return cmd;
}

// --- 한 틱 ---------------------------------------------------------------------

Output Mission::step(const Input& in) {
  now_ = in.time;
  pos_ = {in.x, in.y};
  yaw_ = in.yaw;
  z_ = in.z;
  Output out;
  const bool active = state_ != State::Idle && state_ != State::Done && state_ != State::Failed;
  if (active && in.up_z < cfg_.fall_up_z) {
    emit(EventType::Fell, floor_, 0, pos_);
    fail();
  }
  if (active && state_ != State::Failed && !paused_) {
    if (in.det_fresh && !on_stairs()) {
      absorb(in);
      if (state_ == State::Stairs && phase_ == kStairLook) {
        const Vec2 d = a_top_ - pos_;
        if (std::fabs(wrap(std::atan2(d.y, d.x) - yaw_)) < 0.15) ++look_frames_;
      }
    }
    const State before = state_;
    Command cmd;
    switch (state_) {
      case State::Search: cmd = do_search(); break;
      case State::Scan: cmd = do_scan(); break;
      case State::Approach: cmd = do_approach(); break;
      case State::Extinguish: cmd = do_extinguish(in, out); break;
      case State::Stairs: cmd = do_stairs(); break;
      case State::Return: cmd = do_return(); break;
      case State::Recover: cmd = do_recover(); break;
      default: break;
    }
    const bool walking = before == state_ && !on_stairs() &&
                         (state_ == State::Search || state_ == State::Approach || state_ == State::Stairs ||
                          state_ == State::Return);
    if (walking) check_stuck(cmd);
    if (state_ == State::Recover && before != State::Recover) cmd = {};
    out.cmd = cmd;
  }
  out.state = state_;
  out.floor = floor_;
  out.target = target_;
  out.goal = goal_;
  auto it = floors_.find(floor_);
  if (it != floors_.end()) {
    out.viewpoints_total = static_cast<int>(it->second.vps.size());
    for (const Viewpoint& v : it->second.vps) out.viewpoints_done += v.state != 0 ? 1 : 0;
  }
  return out;
}

}  // namespace hotdog
