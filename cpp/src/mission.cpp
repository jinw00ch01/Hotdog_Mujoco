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
constexpr double kRestandTime = 18.0;   // 물을 이만큼 쏘고도 불이 그대로 보이면 자리를 옮긴다 (큰불도 12초쯤이면 꺼진다)
constexpr int kRestands = 2;            // 불 하나에 자리를 옮겨 보는 횟수
constexpr double kFrontEnter = 0.6;        // 계단 앞 구역의 이만큼 밖에서 차지를 얻는다 (못 얻으면 여기서 기다린다) (m)
constexpr double kFrontLeave = 0.9;        // 이만큼 밖으로 나가면 차지를 놓는다 (m)
constexpr double kWalkingSpeed = 0.25;     // 사람이 이보다 빠르면 걷고 있는 것으로 본다 (m/s)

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
  restand_fire_ = -1;
  restand_count_ = 0;
  recover_count_ = 0;
  stairs_pause_until_ = 0.0;           // 시뮬레이터가 다시 떠서 시간이 0 으로 돌아와도 서 있지 않게
  paused_ = false;
  release_claim();
  retreat_ = false;
  waiting_ = wait_emitted_ = false;
  wait_t0_ = -1.0;
  peer_replan_t_ = -1e9;
  movers_.clear();
  tracking_ = false;
  mouth_t0_ = person_t0_ = -1.0;
  stair_person_t_ = person_replan_t_ = person_last_ = -1e9;
  waiting_person_ = person_emitted_ = person_skip_ = false;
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
  // 사람은 인식기가 추적 번호를 붙여 준다: 걸어 다니는 사람은 다른 층에서 다시 보아도 같은 사람으로 센다
  const bool tracked = d.kind == Kind::Person && d.track > 0;
  if (tracked) {
    for (Object& o : objects_) {
      if (o.kind == Kind::Person && o.track == d.track) return &o;
    }
  }
  Object* best = nullptr;
  double best_d = 1e9;
  for (Object& o : objects_) {
    if (o.kind != d.kind || o.floor != floor_) continue;
    if (tracked && o.track > 0) continue;                // 번호가 다르면 다른 사람이다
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
  if (o.upright && tracking_) return;                    // 서 있거나 걷는 사람은 보일 때마다 피한다 (avoid_people).
                                                         // 사람 추적기가 없으면 그럴 수 없으니 지도에 둔다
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
      n.track = d.kind == Kind::Person ? d.track : 0;
      const double speed = n.track > 0 ? mover_speed(n.track) : -1.0;
      n.upright = d.kind == Kind::Person && (d.upright || speed >= 0.0);
      n.moving = speed > kWalkingSpeed;
      set_keepout(n);
      objects_.push_back(n);
      emit(found_event(d.kind), floor_, n.id, n.pos);
      continue;
    }
    const int id = o->id;
    o->last_seen = now_;
    if (o->kind == Kind::Person) {
      if (o->track == 0) o->track = d.track;
      if (d.upright && !o->upright) {                    // 처음에는 일부만 보여 쓰러진 사람으로 알았다
        clear_keepout(*o);
        o->upright = true;
      }
      // 다른 층에서, 또는 멀리 떨어진 곳에서 다시 보였으면 걸어 다니는 사람이다
      if (o->track > 0 && (o->floor != floor_ || dist(o->pos, {d.x, d.y}) > association_radius(Kind::Person))) {
        clear_keepout(*o);
        o->moving = o->upright = true;
      }
      if (o->upright) {                                  // 마지막으로 본 곳만 적어 둔다
        o->pos = {d.x, d.y};
        o->z = d.z;
        o->floor = floor_;
        continue;
      }
    }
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

// deferred: 사람이 길을 막아 미뤄 둔 불도 고른다 (그 층을 떠나기 전에는 기다리지 않고 다시 가 본다)
Object* Mission::pick_fire(bool deferred) {
  Object* best = nullptr;
  // 다른 로봇이 맡은 층에서는 계단 앞을 막는 불만 끈다. 나머지는 그 로봇의 일이다
  const bool theirs = std::find(peer_floors_.begin(), peer_floors_.end(), floor_) != peer_floors_.end();
  for (Object& o : objects_) {
    if (o.kind != Kind::Fire || o.floor != floor_ || o.status != Status::Active || o.stairs) continue;
    if (theirs && dist(o.pos, front_center()) > cfg_.front_radius + 1.0) continue;
    if (!deferred && o.retry_at > now_) continue;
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

// 같은 층에 있는 다른 로봇과 지금 보이는 사람은 길을 찾는 동안만 지도에 금지 구역으로 넣는다 (움직이는 것이라 지도에
// 박아 둘 수 없다). 걷는 사람은 조금 뒤에 있을 자리도 같이 넣는다. goal 을 덮는 것은 넣지 않는다 (goal 이 없으면 모두 넣는다).
// 돌려주는 번호들은 쓰고 나서 remove_keepout 으로 지운다.
std::vector<int> Mission::add_traffic_discs(GridMap& map, const Vec2* goal) {
  std::vector<int> discs;
  auto covers = [&](Vec2 q, double r) { return goal != nullptr && dist(q, *goal) < r + cfg_.robot_radius + 0.1; };
  for (const Peer& p : peers_) {
    const Vec2 q{p.x, p.y};
    if (!same_floor(p) || p.claim_lo != p.claim_hi || covers(q, cfg_.peer_radius)) continue;
    discs.push_back(map.add_keepout(q, cfg_.peer_radius));
  }
  for (const Mover& p : movers_) {
    const Vec2 q{p.x, p.y}, v{p.vx, p.vy};
    const bool walking = norm(v) > kWalkingSpeed;
    const double r = walking ? cfg_.person_radius : cfg_.person_still_radius;
    if (!same_level(p) || covers(q, r)) continue;
    discs.push_back(map.add_keepout(q, r));
    const Vec2 lead = q + v * 0.9;
    if (walking && !covers(lead, r)) discs.push_back(map.add_keepout(lead, r));
  }
  return discs;
}

bool Mission::go_to(Vec2 goal, double reach) {
  GridMap& map = floors_[floor_].map;
  std::vector<Vec2> path;
  // 다른 로봇이나 사람을 넣어서 길이 없으면 빼고 다시 찾는다 (그때는 가다가 그 앞에서 기다린다: traffic)
  const std::vector<int> discs = add_traffic_discs(map, &goal);
  bool ok = plan(map, pos_, goal, plan_, path);
  for (int id : discs) map.remove_keepout(id);
  if (!ok && !discs.empty()) ok = plan(map, pos_, goal, plan_, path);
  if (!ok) return false;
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
  // 계단으로 올라와 이 층을 수색한다: 계단 앞 구역을 벗어날 때까지 차지는 두되 방향은 내려놓는다
  claim_dir_ = claim_stop_ = 0;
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
    if (!stairs_clear()) {               // 계단 안에 사람이 보인다: 다 지나갈 때까지 기다린다 (다음 틱에 다시 본다)
      wait_for_person(0);
      return;
    }
    // 위층 계단 앞까지 비어 있어야 올라간다. 아니면 계단 앞에 선 채로 기다린다 (다음 틱에 다시 묻는다)
    if (!peers_.empty() && !try_claim(floor_, floor_ + 1, +1)) return;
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
    release_claim();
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
    if (Object* fire = pick_fire(true)) {
      begin_approach(*fire);
    } else {
      finish_floor();
    }
    return {};
  }
  if (person_skip_) {                    // 살필 곳으로 가는 길을 사람이 오래 막고 서 있다
    person_skip_ = false;
    person_t0_ = -1.0;
    if (have_goal_ && vp_ >= 0) {
      const bool near = dist(pos_, fd.vps[vp_].pos) < 2.0;
      have_goal_ = false;
      recover_count_ = 0;
      if (near && fd.vps[vp_].scan) {    // 가까이 왔으면 여기서 둘러본다
        begin_scan();
      } else {
        skip_viewpoint();
      }
      return {};
    }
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
      if (Object* fire = pick_fire(true)) {      // 미뤄 둔 불이 있으면 층을 떠나기 전에 다시 가 본다
        begin_approach(*fire);
      } else {
        finish_floor();
      }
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

// 불을 끌 자리를 고른다. 다른 로봇과 보이는 사람이 막고 있는 자리는 고르지 않는다: 그 너머의 자리를 골랐다가는 사람이
// 비킬 때까지 서 있게 된다. 그렇게 해서 고를 자리가 없으면 그들을 빼고 고른다 (그때는 가다가 기다린다).
bool Mission::pick_standoff(const Object& fire, Vec2& out) {
  GridMap& map = floors_[floor_].map;
  const std::vector<int> discs = add_traffic_discs(map, nullptr);
  bool ok = pick_standoff_in(map, fire, out);
  for (int id : discs) map.remove_keepout(id);
  if (!ok && !discs.empty()) ok = pick_standoff_in(map, fire, out);
  return ok;
}

bool Mission::pick_standoff_in(const GridMap& map, const Object& fire, Vec2& out) const {
  const Flood fl = flood(map, pos_, plan_);
  if (fl.start < 0) return false;
  double best = 1e18;
  bool found = false;
  const double radii[] = {0.0, 0.4, -0.4, 0.8, -0.7};
  const bool whole = restand_fire_ == fire.id && restand_count_ > 0;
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
      if (whole) {
        // 물이 닿지 않아 자리를 옮기는 불이다: 그 자리 둘레는 피하고, 불의 양쪽 끝까지 보이는 자리를 먼저 고른다
        if (dist(p, restand_pos_) < 1.0) score += 50.0;
        const Vec2 d = fire.pos - p;
        const Vec2 side = Vec2{-d.y, d.x} * (0.6 * fire.size / std::max(norm(d), 1e-6));
        if (!map.sight(p, fire.pos + side, 0.15) || !map.sight(p, fire.pos - side, 0.15)) score += 20.0;
      }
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
  if (person_skip_) {                    // 불로 가는 길을 사람이 오래 막고 서 있다
    person_skip_ = false;
    person_t0_ = -1.0;
    defer(*fire);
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
  // 물을 오래 쏘는데도 불이 그대로 보인다: 물이 불에 제대로 닿지 않는 자리다. 문설주 너머로 불의 한쪽만 보고 멈추면
  // 보이는 쪽만 겨누게 되고 물은 문설주에 맞는다. 불이 온전히 보이는 다른 자리를 골라 옮긴다 (못 고르면 그대로 쏜다).
  if (ext_seen_ && !fire->stairs && now_ - ext_t0_ > kRestandTime) {
    if (restand_fire_ != fire->id) {
      restand_fire_ = fire->id;
      restand_count_ = 0;
    }
    if (restand_count_ < kRestands) {
      ++restand_count_;
      restand_pos_ = pos_;
      Vec2 stand;
      if (pick_standoff(*fire, stand) && dist(stand, pos_) > 2.0 * kStandReach && go_to(stand, kStandReach)) {
        state_ = State::Approach;
        have_goal_ = true;
        replan_ = false;
        return {};
      }
      restand_count_ = kRestands;                        // 옮길 자리가 없다: 여기서 끝까지 쏜다
    }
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

void Mission::note_fire_out(int floor, Vec2 pos, double size) {
  for (std::size_t i = 0; i < objects_.size(); ++i) {
    Object& o = objects_[i];
    if (o.kind != Kind::Fire || o.floor != floor || o.status != Status::Active) continue;
    if (dist(o.pos, pos) > fire_radius(o.size, size)) continue;
    o.status = Status::Extinguished;
    o.reseen = 0;
    clear_keepout(o);
    emit(EventType::FireOutByPeer, o.floor, o.id, o.pos);
    if (o.id != target_) continue;
    target_ = -1;
    if (state_ == State::Approach || state_ == State::Extinguish) {
      if (o.stairs) {
        begin_stair_look();
      } else {
        state_ = State::Search;
        have_goal_ = false;
      }
    }
  }
}

// 불로 가는 길을 사람이 막고 서 있다. 문간에 마주 서 있으면 사람도 나오지 못하므로, 자리를 비켜 다른 곳부터 보고
// 조금 뒤에 다시 온다. 몇 번을 다시 와도 막혀 있으면 포기한다.
void Mission::defer(Object& fire) {
  if (fire.stairs || ++fire.deferred > cfg_.person_retries) {
    give_up(fire);
    return;
  }
  fire.retry_at = now_ + cfg_.person_retry;
  emit(EventType::FireDeferred, fire.floor, fire.id, fire.pos);
  target_ = -1;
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
      double reach = 0.0;
      const Vec2 goal = foot_goal(a_foot_, reach);
      if (!go_to(goal, reach)) {
        fail();
        return {};
      }
      have_goal_ = true;
    }
    const Command cmd = follower_.update(pos_, yaw_);
    if (follower_.done()) {
      if (retreat_) return {};           // 물러난 자리에서 기다린다
      begin_stair_look();
    } else if (!retreat_ && stair_hold(+1)) {
      return {};                         // 계단에 들어선 사람이 다 나올 때까지 계단 앞 어귀에서 머문다
    }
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
  if (person_on_stairs_ahead()) {        // 계단 위 바로 앞에 사람이 있다: 서서 기다린다
    stairs_t0_ = stuck_t0_ = now_;
    stuck_pos_ = pos_;
    return {};
  }
  const Command cmd = stairs_command();
  if (follower_.done()) {
    floor_ += 1;
    mouth_t0_ = stairs_t0_;              // 이 계단을 타는 동안 사람은 위층의 계단에도 새로 들어서지 않았다
    if (claim_lo_ > 0) claim_lo_ = claim_hi_ = floor_;       // 지나온 계단과 아래층 계단 앞을 놓는다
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
      double reach = 0.0;
      const Vec2 goal = foot_goal(b_foot_, reach);
      if (!go_to(goal, reach)) {
        fail();
        return {};
      }
      have_goal_ = true;
    }
    const Command cmd = follower_.update(pos_, yaw_);
    if (follower_.done() && retreat_) return {};             // 물러난 자리에서 기다린다
    if (!follower_.done() && !retreat_ && stair_hold(-1)) return {};      // 계단 앞 어귀에서 머문다
    if (follower_.done() && !stairs_clear()) {               // 계단 안에 사람이 보인다: 다 지나갈 때까지 기다린다
      wait_for_person(0);
      return {};
    }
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
    if (!follower_.done()) {
      // 사람: 한 층을 내려와 다음 계단으로 돌아 들어가기 전에, 그 계단에 들어선 사람이 다 나올 시간이 지났는지 보고
      // (내려온 자리에서 기다린다: 계단 입구는 올라온 사람이 나오는 길목이다), 입구에서는 계단 안에 사람이 보이는지 본다
      const int from = stairs_from_ - follower_.index() / 4;
      const bool turning = follower_.index() % 4 == 0 && from > 1 && from < stairs_from_;
      const bool at_mouth = follower_.index() % 4 <= 1 && from > 1 && dist(pos_, b_foot_) < 0.6;
      bool hold = turning && stair_hold(-1);
      if (!hold && at_mouth && !stairs_clear()) {
        wait_for_person(0);
        hold = true;
      }
      if (!hold) hold = person_on_stairs_ahead();
      if (hold) {
        stairs_t0_ = stuck_t0_ = now_;
        stuck_pos_ = pos_;
        return {};
      }
    }
    if (!peers_.empty() && !follower_.done()) {
      // 한 층씩: 내려갈 계단과 아래층 계단 앞이 비어 있어야 계단에 들어선다. 아니면 계단 입구에서 기다린다
      const int from = stairs_from_ - follower_.index() / 4;
      if (follower_.index() % 4 <= 1 && from > 1 && (claim_lo_ == 0 || claim_lo_ > from - 1) &&
          dist(pos_, b_foot_) < 0.6 && !try_claim(from - 1, from, -1)) {
        stairs_t0_ = stuck_t0_ = now_;
        stuck_pos_ = pos_;
        return {};
      }
    }
    const Command cmd = stairs_command();
    const int arrived = follower_.done() ? 1 : std::max(1, stairs_from_ - follower_.index() / 4);
    while (floor_ > arrived) {
      floor_ -= 1;
      if (claim_lo_ > 0) claim_lo_ = claim_hi_ = floor_;     // 지나온 계단과 위층 계단 앞을 놓는다
      emit(EventType::StairsDone, floor_, 0, pos_);
      mouth_t0_ = stairs_t0_;            // 이 계단을 타는 동안 사람은 아래층의 계단에도 새로 들어서지 않았다
      stairs_t0_ = now_;
    }
    if (follower_.done()) {
      phase_ = kNavHome;
      have_goal_ = false;
      if (claim_lo_ > 0) claim_dir_ = 0;                     // 계단은 다 탔다. 계단 앞을 벗어나면 차지도 놓는다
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
    release_claim();
    return {};
  }
  return cmd;
}

// --- 다른 로봇과 길 나누기 ---------------------------------------------------------

// dir 방향으로 계단을 타면 어느 층에서 계단을 벗어나는가: 올라갈 때는 다음에 수색할 층, 내려갈 때는 1층.
int Mission::stop_floor(int dir) const {
  if (dir < 0) return 1;
  for (int f : plan_floors_) {
    if (f > floor_) return f;
  }
  return floor_ + 1;
}

// [lo, hi] 층의 계단 구역(lo 층 계단 앞 ~ hi 층 계단 앞)을 dir 방향으로 써도 되는가.
//   다른 로봇의 차지와 겹치면 안 된다.
//   계단을 타려는 것이면(dir 가 0 이 아니면), 반대 방향으로 타고 있는 로봇이 지나갈 층들과 내가 지나갈 층들이
//   겹쳐도 안 된다. 계단 안에서 마주 서면 비켜설 곳이 없다.
// 아주 오래 기다렸으면 그냥 쓴다: 상대가 쓰러져서 차지를 영영 놓지 못할 때를 위한 것이다.
bool Mission::claim_free(int lo, int hi, int dir, int* blocker) const {
  if (wait_t0_ >= 0.0 && now_ - wait_t0_ > cfg_.peer_timeout) return true;
  const int stop = stop_floor(dir);
  const int a = dir < 0 ? std::min(stop, lo) : lo;
  const int b = dir > 0 ? std::max(stop, hi) : hi;
  for (const Peer& p : peers_) {
    if (p.claim_lo <= 0) continue;
    bool clash = p.claim_lo <= hi && p.claim_hi >= lo;
    if (!clash && dir != 0 && p.claim_dir == -dir) {
      const int pa = p.claim_dir < 0 ? std::min(p.claim_stop, p.claim_lo) : p.claim_lo;
      const int pb = p.claim_dir > 0 ? std::max(p.claim_stop, p.claim_hi) : p.claim_hi;
      clash = pa <= b && pb >= a;
    }
    if (clash) {
      if (blocker != nullptr) *blocker = p.id;
      return false;
    }
  }
  return true;
}

bool Mission::try_claim(int lo, int hi, int dir) {
  int blocker = -1;
  if (!claim_free(lo, hi, dir, &blocker)) {
    wait_for(blocker);
    return false;
  }
  claim_lo_ = lo;
  claim_hi_ = hi;
  claim_dir_ = dir;
  claim_stop_ = dir != 0 ? stop_floor(dir) : 0;
  return true;
}

void Mission::release_claim() { claim_lo_ = claim_hi_ = claim_dir_ = claim_stop_ = 0; }

// 이번 틱은 다른 로봇을 기다린다. 1초 넘게 이어지면 한 번 알린다.
void Mission::wait_for(int peer) {
  waiting_ = true;
  wait_peer_ = peer;
  if (wait_t0_ < 0.0) {
    wait_t0_ = now_;
    wait_emitted_ = false;
  }
  if (!wait_emitted_ && now_ - wait_t0_ > 1.0) {
    emit(EventType::Yield, floor_, peer, pos_);
    wait_emitted_ = true;
  }
}

// 계단 앞 구역 밖에서 기다릴 곳: 이 층의 살필 자리(1층이면 출발한 자리도) 가운데 구역 밖에 있고 가장 가까운 곳.
bool Mission::pick_retreat(Vec2& out) const {
  const Vec2 c = front_center();
  const double away = cfg_.front_radius + kFrontLeave + 0.3;
  double best = 1e9;
  auto consider = [&](Vec2 p) {
    if (dist(p, c) > away && dist(p, pos_) < best) {
      best = dist(p, pos_);
      out = p;
    }
  };
  const auto it = floors_.find(floor_);
  if (it != floors_.end()) {
    for (const Viewpoint& v : it->second.vps) consider(v.pos);
  }
  if (floor_ == 1) consider(home_);
  return best < 1e8;
}

// 계단 입구로 가는 지금, 계단을 어느 쪽으로 탈 것인가. 마지막 층에서도 수색을 마치면 계단 앞으로 가서 위쪽
// 계단참을 올려다보는데, 그 뒤에 탈 계단은 내려가는 쪽이다.
int Mission::stairs_dir() const {
  if (state_ == State::Stairs && floor_ < last_target()) return +1;
  return cfg_.return_home && floor_ > 1 ? -1 : 0;
}

// 계단 입구로 가는 길의 목표. 자리를 내주려고 물러나는 중이면 물러날 곳이다.
Vec2 Mission::foot_goal(Vec2 foot, double& reach) const {
  reach = retreat_ ? kViewpointReach : kStairFootReach;
  return retreat_ ? retreat_goal_ : foot;
}

// 층 안을 걸을 때 매 틱: 계단 앞 구역의 차지를 얻고 놓으며, 가는 길 바로 앞에 다른 로봇이 있으면 선다.
// 다른 로봇이 없으면(peers 가 비면) 아무것도 바꾸지 않는다.
Command Mission::traffic(Command cmd) {
  if (peers_.empty()) return avoid_people(cmd);
  const double d = dist(pos_, front_center());
  // 계단을 타러 가는 길이면 구역에 들어설 때 방향까지 얻는다. 그래야 계단 앞에 선 채로 마주 오는 로봇을 막지 않는다
  const bool to_stairs = (state_ == State::Stairs || state_ == State::Return) && (phase_ == kNavFoot || phase_ == kStairLook);
  const int want = to_stairs ? stairs_dir() : 0;
  bool at_front = claim_lo_ == floor_ && claim_hi_ == floor_;
  if (at_front) {
    // 둘이 같은 때에 겹치는 차지를 얻었다 (서로의 소식이 한 박자 늦게 올 때만 생긴다): 계단에 들어선 쪽, 그다음 번호가
    // 작은 쪽이 갖는다. 다른 쪽은 구역이 겹쳤으면 차지를 놓고, 방향만 부딪쳤으면 방향을 내려놓는다
    for (const Peer& p : peers_) {
      if (p.claim_lo <= 0 || !(p.claim_lo != p.claim_hi || p.id < cfg_.id)) continue;
      if (p.claim_lo <= claim_hi_ && p.claim_hi >= claim_lo_) {
        release_claim();
        at_front = false;
        break;
      }
      if (claim_dir_ == 0 || p.claim_dir != -claim_dir_) continue;
      const int a = claim_dir_ < 0 ? std::min(claim_stop_, claim_lo_) : claim_lo_;
      const int b = claim_dir_ > 0 ? std::max(claim_stop_, claim_hi_) : claim_hi_;
      const int pa = p.claim_dir < 0 ? std::min(p.claim_stop, p.claim_lo) : p.claim_lo;
      const int pb = p.claim_dir > 0 ? std::max(p.claim_stop, p.claim_hi) : p.claim_hi;
      if (pa <= b && pb >= a) claim_dir_ = claim_stop_ = 0;
    }
  }
  if (claim_lo_ == 0) {
    if (retreat_) {                      // 구역 밖으로 다 물러났다: 다시 계단 쪽으로 가서 구역 어귀에서 기다린다
      retreat_ = false;
      replan_ = true;
    }
    if (d < cfg_.front_radius + kFrontEnter && !try_claim(floor_, floor_, want)) return {};
  } else if (at_front) {
    if (d > cfg_.front_radius + kFrontLeave) {
      release_claim();
    } else if (want == 0) {
      claim_dir_ = claim_stop_ = 0;
    } else if (claim_dir_ != want) {
      // 수색하다가, 또는 계단으로 올라와서 구역 안에 있던 것이다. 방향을 얻지 못하면 마주 오는 로봇이 이 구역을
      // 지나가야 한다는 뜻이니 구역 밖으로 물러난다
      int blocker = -1;
      if (claim_free(floor_, floor_, want, &blocker)) {
        claim_dir_ = want;
        claim_stop_ = stop_floor(want);
        if (retreat_) {
          retreat_ = false;
          replan_ = true;
        }
      } else {
        wait_for(blocker);
        if (!retreat_ && pick_retreat(retreat_goal_)) {
          retreat_ = true;
          replan_ = true;
          phase_ = kNavFoot;
        }
        if (!retreat_) return {};        // 물러날 곳이 없다: 그 자리에서 기다린다
      }
    }
  }
  if (std::fabs(cmd.vx) < 0.05 && std::fabs(cmd.vy) < 0.05) return cmd;      // 제자리에서 도는 것은 막지 않는다
  for (const Peer& p : peers_) {
    const Vec2 q{p.x, p.y};
    if (!same_floor(p) || p.claim_lo != p.claim_hi) continue;                // 계단 위에 있는 로봇은 벽 너머다
    if (follower_.clearance_ahead(pos_, q, cfg_.peer_ahead) > cfg_.peer_block) continue;
    // 가는 길 바로 앞에 다른 로봇이 있다: 서서 돌아갈 길을 다시 찾는다. 계단 차지가 있는 쪽, 그다음 번호가 작은 쪽이
    // 먼저 찾고 다른 쪽은 좀 더 기다린다 (둘이 같이 돌아가려다 다시 마주치지 않게)
    const bool first = (claim_lo_ > 0) != (p.claim_lo > 0) ? claim_lo_ > 0 : cfg_.id < p.id;
    const double patience = first ? 1.0 : cfg_.peer_patience;
    wait_for(p.id);
    if (now_ - wait_t0_ > patience && now_ - peer_replan_t_ > patience) {
      replan_ = true;
      peer_replan_t_ = now_;
    }
    return {};
  }
  return avoid_people(cmd);
}

// --- 사람 피하기 ----------------------------------------------------------------
//
// 사람은 Input 의 movers 로 받는다: 지금 로봇에서 보이는, 서 있거나 걷는 사람들의 자리와 속도다. 사람은 언제든 걸어
// 갈 수 있어서 지도에 박아 두지 않고 (쓰러진 사람과 서 있는 것만 본 사람은 예전처럼 금지 구역으로 둔다), 보일 때마다
// 피한다: 길을 찾을 때는 원으로 돌아가고 (go_to), 가는 길 바로 앞에 있으면 선다 (avoid_people).
// 계단은 폭이 1.3 m 라 비켜 갈 수 없다. 그래서 계단 구간에는 사람과 같이 들어가지 않는다 (stair_hold, stairs_clear).

double Mission::mover_speed(int track) const {
  for (const Mover& p : movers_) {
    if (p.id == track) return std::hypot(p.vx, p.vy);
  }
  return -1.0;
}

// 매 틱: 계단 앞 구역에 머문 시간과 계단 안에 사람이 보인 때를 적고, 알던 사람이 걸어 다니는지 본다.
void Mission::watch_people() {
  if (!on_stairs()) {
    if (dist(pos_, front_center()) < cfg_.front_radius) {
      if (mouth_t0_ < 0.0) mouth_t0_ = now_;
    } else {
      mouth_t0_ = -1.0;
    }
  }
  for (const Mover& p : movers_) {
    const Vec2 q{p.x, p.y};
    if (in_stair_zone(q)) stair_person_t_ = now_;
    if (on_stairs() || !same_level(p)) continue;
    for (Object& o : objects_) {
      if (o.kind != Kind::Person || o.track != p.id) continue;
      clear_keepout(o);                  // (금지 구역은 아직 o.floor 의 지도에 있다. floor 를 바꾸기 전에 지운다)
      if (std::hypot(p.vx, p.vy) > kWalkingSpeed || o.floor != floor_ || dist(o.pos, q) > 1.0) o.moving = true;
      o.upright = true;
      o.pos = q;
      o.z = p.z;
      o.floor = floor_;
      o.last_seen = now_;
    }
  }
}

// 이번 틱은 사람을 기다린다. 1초 넘게 이어지면 한 번 알린다 (track 은 그 사람의 번호, 계단 앞에서 머무는 것이면 0).
void Mission::wait_for_person(int track) {
  waiting_person_ = true;
  person_last_ = now_;
  if (person_t0_ < 0.0) {
    person_t0_ = now_;
    person_emitted_ = false;
  }
  if (!person_emitted_ && now_ - person_t0_ > 1.0) {
    emit(EventType::PersonWait, floor_, track, pos_);
    person_emitted_ = true;
  }
}

// 층에서 계단을 타러 계단 앞 구역에 들어섰다. 사람은 로봇이 이 구역에 있으면 계단에 새로 들어서지 않으므로, 이미
// 들어선 사람이 다 빠져나올 시간만큼 어귀에서 머문다. 계단 입구는 그 사람들이 나오는 길목이라 미리 가 있으면 안 된다.
// 계단으로 올라오거나 내려온 층에서는 그 계단에 들어선 때부터 센다 (그동안 사람은 위아래 계단에도 들어서지 않았다).
bool Mission::stair_hold(int dir) {
  const double hold = dir > 0 ? cfg_.stair_hold_up : cfg_.stair_hold_down;
  if (hold <= 0.0 || mouth_t0_ < 0.0 || now_ - mouth_t0_ >= hold) return false;
  wait_for_person(0);
  return true;
}

// 계단 입구에 섰다: 방금까지 계단 안에 사람이 보였으면 들어서지 않는다.
bool Mission::stairs_clear() const { return now_ - stair_person_t_ > cfg_.stair_clear; }

// 계단 위에서 가는 쪽 바로 앞에 사람이 보이는가. 규칙대로면 생기지 않는 일이다 (사람도 로봇이 있는 계단에는 들어서지
// 않는다). 그래도 보이면 서서 기다린다: 사람이 들어온 쪽으로 물러난다.
bool Mission::person_on_stairs_ahead() const {
  for (const Mover& p : movers_) {
    if (std::fabs(p.z - (z_ - 0.3)) > 1.8) continue;
    if (follower_.clearance_ahead(pos_, {p.x, p.y}, cfg_.stair_gap) < 0.8) return true;
  }
  return false;
}

// 층 안을 걸을 때 매 틱: 가는 길 바로 앞에 사람이 있으면 (걷는 사람은 조금 뒤에 있을 자리에 있어도) 선다.
// 서서 1초가 지나면 돌아갈 길을 찾고, 그 뒤로는 2초마다 다시 찾는다. 사람도 로봇을 보고 비킨다.
Command Mission::avoid_people(Command cmd) {
  if (movers_.empty()) return cmd;
  if (std::fabs(cmd.vx) < 0.05 && std::fabs(cmd.vy) < 0.05) return cmd;      // 제자리에서 도는 것은 막지 않는다
  for (const Mover& p : movers_) {
    if (!same_level(p)) continue;
    const Vec2 q{p.x, p.y};
    const Vec2 lead = q + Vec2{p.vx, p.vy} * cfg_.person_lead;
    const bool walking = std::hypot(p.vx, p.vy) > kWalkingSpeed;
    double gap = follower_.clearance_ahead(pos_, q, cfg_.person_ahead);
    if (walking) gap = std::min(gap, follower_.clearance_ahead(pos_, lead, cfg_.person_ahead));
    if (gap > (walking ? cfg_.person_block : cfg_.person_still_block)) continue;
    wait_for_person(p.id);
    // 서 있는 사람은 바로 돌아갈 길을 찾고, 걷는 사람은 지나가기를 1초 기다려 본 뒤에 찾는다. 그 뒤로는 2초마다
    if ((!walking || now_ - person_t0_ > 1.0) && now_ - person_replan_t_ > 2.0) {
      replan_ = true;
      person_replan_t_ = now_;
    }
    // 살필 곳으로 가는 길을 너무 오래 막고 있으면 그 자리는 가까이에서 둘러보거나 건너뛴다 (do_search).
    // 불로 가는 길이면 그 불을 미뤄 두고 다른 곳부터 본다 (do_approach)
    if ((state_ == State::Search || state_ == State::Approach) && now_ - person_t0_ > cfg_.person_timeout) {
      person_skip_ = true;
    }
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
  // 뒷걸음으로 빠져나온다. 바로 뒤에 사람이 있으면 서 있는다
  const Vec2 back{-std::cos(yaw_), -std::sin(yaw_)};
  for (const Mover& p : movers_) {
    const Vec2 d = Vec2{p.x, p.y} - pos_;
    if (same_level(p) && norm(d) < 1.0 && d.x * back.x + d.y * back.y > 0.0) return {};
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
  peers_.assign(in.peers, in.peers + (in.peers != nullptr ? std::max(in.n_peers, 0) : 0));
  movers_.assign(in.movers, in.movers + (in.movers != nullptr ? std::max(in.n_movers, 0) : 0));
  tracking_ = tracking_ || in.tracking || !movers_.empty();
  waiting_ = false;
  waiting_person_ = false;
  Output out;
  const bool active = state_ != State::Idle && state_ != State::Done && state_ != State::Failed;
  if (active && in.up_z < cfg_.fall_up_z) {
    emit(EventType::Fell, floor_, 0, pos_);
    fail();
  }
  if (active && state_ != State::Failed && !paused_) {
    watch_people();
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
    if (walking) {
      cmd = traffic(cmd);
      check_stuck(cmd);
    }
    if (state_ == State::Recover && before != State::Recover) cmd = {};
    out.cmd = cmd;
    if (!waiting_) wait_t0_ = -1.0;
    if (!waiting_person_ && now_ - person_last_ > 1.5) person_t0_ = -1.0;
  }
  out.claim_lo = claim_lo_;
  out.claim_hi = claim_hi_;
  out.claim_dir = claim_dir_;
  out.claim_stop = claim_stop_;
  out.waiting = waiting_;
  out.waiting_person = waiting_person_;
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

// --- 층 나누기 -----------------------------------------------------------------

std::vector<int> assign_floors(const std::vector<int>& floors, int robots, double search_time, double stair_time) {
  const int n = static_cast<int>(floors.size());
  std::vector<int> owner(n, 0);
  if (n == 0 || robots <= 1) return owner;
  double combos = 1.0;
  for (int i = 0; i < n; ++i) combos *= robots;
  if (combos > 2e6) {                    // 너무 많으면 높은 층부터 돌아가며 나눈다
    std::vector<int> idx(n);
    for (int i = 0; i < n; ++i) idx[i] = i;
    std::sort(idx.begin(), idx.end(), [&](int a, int b) { return floors[a] > floors[b]; });
    for (int k = 0; k < n; ++k) owner[idx[k]] = k % robots;
    return owner;
  }
  std::vector<int> cur(n, 0), best;
  double best_max = 1e18, best_sum = 1e18;
  while (true) {
    double worst = 0.0, sum = 0.0;
    for (int r = 0; r < robots; ++r) {
      int count = 0, top = 1;
      for (int i = 0; i < n; ++i) {
        if (cur[i] == r) {
          ++count;
          top = std::max(top, floors[i]);
        }
      }
      const double t = count == 0 ? 0.0 : count * search_time + 2.0 * (top - 1) * stair_time;
      worst = std::max(worst, t);
      sum += t;
    }
    if (worst < best_max - 1e-9 || (worst < best_max + 1e-9 && sum < best_sum - 1e-9)) {
      best_max = worst;
      best_sum = sum;
      best = cur;
    }
    int k = 0;
    while (k < n && ++cur[k] == robots) cur[k++] = 0;
    if (k == n) break;
  }
  // 번호를 다시 붙인다: 가장 높은 층이 든 묶음이 0번, 그다음으로 높은 층이 든 묶음이 1번 ...
  std::vector<int> top(robots, 0), order(robots);
  for (int i = 0; i < n; ++i) top[best[i]] = std::max(top[best[i]], floors[i]);
  for (int r = 0; r < robots; ++r) order[r] = r;
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return top[a] > top[b]; });
  std::vector<int> rename(robots, 0);
  for (int r = 0; r < robots; ++r) rename[order[r]] = r;
  for (int i = 0; i < n; ++i) owner[i] = rename[best[i]];
  return owner;
}

}  // namespace hotdog
