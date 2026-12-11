#include "hotdog/c_api.h"

#include <algorithm>
#include <vector>

#include "hotdog/mission.hpp"
#include "hotdog/scout.hpp"
#include "hotdog/water.hpp"

using namespace hotdog;

struct hd_mission {
  Mission mission;
  std::vector<Peer> peers;
  std::vector<Mover> movers;
  bool tracking = false;               // hd_mission_set_people 이 한 번이라도 불렸다
  explicit hd_mission(const MissionConfig& cfg) : mission(cfg) {}
};

struct hd_water {
  WaterJet jet;
  explicit hd_water(const WaterParams& p) : jet(p) {}
};

struct hd_scout {
  Scout scout;
  std::vector<ScoutDetection> det;
  explicit hd_scout(const ScoutConfig& c) : scout(c) {}
};

namespace {

MissionConfig to_config(const hd_config& c) {
  MissionConfig m;
  m.floors = c.floors;
  m.top_floor = c.top_floor;
  m.return_home = c.return_home != 0;
  m.walk_speed = c.walk_speed;
  m.stair_speed = c.stair_speed;
  m.turn_rate = c.turn_rate;
  m.robot_radius = c.robot_radius;
  m.standoff = c.standoff;
  m.fire_margin = c.fire_margin;
  m.person_margin = c.person_margin;
  m.scan_angle = c.scan_angle;
  m.acquire_time = c.acquire_time;
  m.fire_gone_time = c.fire_gone_time;
  m.extinguish_timeout = c.extinguish_timeout;
  m.stairs_timeout = c.stairs_timeout;
  m.stuck_time = c.stuck_time;
  m.nozzle_height = c.nozzle_height;
  m.cannon_forward = c.cannon_forward;
  m.barrel_length = c.barrel_length;
  m.water_speed = c.water_speed;
  m.fall_up_z = c.fall_up_z;
  m.id = c.id;
  m.front_radius = c.front_radius;
  m.peer_ahead = c.peer_ahead;
  m.peer_block = c.peer_block;
  m.peer_radius = c.peer_radius;
  m.peer_patience = c.peer_patience;
  m.peer_timeout = c.peer_timeout;
  m.person_radius = c.person_radius;
  m.person_still_radius = c.person_still_radius;
  m.person_ahead = c.person_ahead;
  m.person_block = c.person_block;
  m.person_still_block = c.person_still_block;
  m.person_lead = c.person_lead;
  m.person_timeout = c.person_timeout;
  m.stair_hold_up = c.stair_hold_up;
  m.stair_hold_down = c.stair_hold_down;
  m.stair_clear = c.stair_clear;
  m.stair_gap = c.stair_gap;
  return m;
}

}  // namespace

extern "C" {

int hd_abi_version(void) { return HD_ABI_VERSION; }

int hd_sizeof(int which) {
  switch (which) {
    case 0: return sizeof(hd_config);
    case 1: return sizeof(hd_detection);
    case 2: return sizeof(hd_input);
    case 3: return sizeof(hd_output);
    case 4: return sizeof(hd_object);
    case 5: return sizeof(hd_event);
    case 6: return sizeof(hd_viewpoint);
    case 7: return sizeof(hd_water_config);
    case 8: return sizeof(hd_water_stats);
    case 9: return sizeof(hd_scout_config);
    case 10: return sizeof(hd_scout_detection);
    case 11: return sizeof(hd_scout_input);
    case 12: return sizeof(hd_scout_output);
    case 13: return sizeof(hd_sighting);
    case 14: return sizeof(hd_floor_summary);
    case 15: return sizeof(hd_peer);
    case 16: return sizeof(hd_mover);
    default: return 0;
  }
}

void hd_default_config(hd_config* c) {
  const MissionConfig m;
  c->floors = m.floors;
  c->top_floor = m.top_floor;
  c->return_home = m.return_home ? 1 : 0;
  c->id = m.id;
  c->walk_speed = m.walk_speed;
  c->stair_speed = m.stair_speed;
  c->turn_rate = m.turn_rate;
  c->robot_radius = m.robot_radius;
  c->standoff = m.standoff;
  c->fire_margin = m.fire_margin;
  c->person_margin = m.person_margin;
  c->scan_angle = m.scan_angle;
  c->acquire_time = m.acquire_time;
  c->fire_gone_time = m.fire_gone_time;
  c->extinguish_timeout = m.extinguish_timeout;
  c->stairs_timeout = m.stairs_timeout;
  c->stuck_time = m.stuck_time;
  c->nozzle_height = m.nozzle_height;
  c->cannon_forward = m.cannon_forward;
  c->barrel_length = m.barrel_length;
  c->water_speed = m.water_speed;
  c->fall_up_z = m.fall_up_z;
  c->front_radius = m.front_radius;
  c->peer_ahead = m.peer_ahead;
  c->peer_block = m.peer_block;
  c->peer_radius = m.peer_radius;
  c->peer_patience = m.peer_patience;
  c->peer_timeout = m.peer_timeout;
  c->person_radius = m.person_radius;
  c->person_still_radius = m.person_still_radius;
  c->person_ahead = m.person_ahead;
  c->person_block = m.person_block;
  c->person_still_block = m.person_still_block;
  c->person_lead = m.person_lead;
  c->person_timeout = m.person_timeout;
  c->stair_hold_up = m.stair_hold_up;
  c->stair_hold_down = m.stair_hold_down;
  c->stair_clear = m.stair_clear;
  c->stair_gap = m.stair_gap;
}

hd_mission* hd_mission_create(const hd_config* cfg) { return new hd_mission(to_config(*cfg)); }

void hd_mission_destroy(hd_mission* m) { delete m; }

void hd_mission_set_floor_map(hd_mission* m, int floor, int nx, int ny, double res, double x0, double y0,
                              const uint8_t* occ, const uint8_t* high) {
  m->mission.set_floor_map(floor, GridMap(nx, ny, res, x0, y0, occ, high));
}

void hd_mission_set_viewpoints(hd_mission* m, int floor, const hd_viewpoint* pts, int n) {
  std::vector<Viewpoint> v;
  for (int i = 0; i < n; ++i) v.push_back({{pts[i].x, pts[i].y}, pts[i].scan != 0, 0});
  m->mission.set_viewpoints(floor, v);
}

void hd_mission_set_stairs(hd_mission* m, const double* xy) {
  m->mission.set_stairs({xy[0], xy[1]}, {xy[2], xy[3]}, {xy[4], xy[5]}, {xy[6], xy[7]});
}

void hd_mission_set_stair_zone(hd_mission* m, const double* box) {
  m->mission.set_stair_zone({box[0], box[1]}, {box[2], box[3]});
}

void hd_mission_set_targets(hd_mission* m, const int32_t* floors, int n) {
  m->mission.set_targets(std::vector<int>(floors, floors + std::max(n, 0)));
}

void hd_mission_set_peer_floors(hd_mission* m, const int32_t* floors, int n) {
  m->mission.set_peer_floors(std::vector<int>(floors, floors + n));
}

void hd_mission_note_fire_out(hd_mission* m, int floor, double x, double y, double size) {
  m->mission.note_fire_out(floor, {x, y}, size);
}

void hd_mission_set_home(hd_mission* m, double x, double y) { m->mission.set_home({x, y}); }

void hd_mission_start(hd_mission* m, int floor, double x, double y, double time) {
  m->mission.start(floor, {x, y}, time);
}

void hd_mission_set_paused(hd_mission* m, int paused) { m->mission.set_paused(paused != 0); }

void hd_mission_set_peers(hd_mission* m, const hd_peer* peers, int n) {
  m->peers.clear();
  for (int i = 0; i < n; ++i) {
    const hd_peer& p = peers[i];
    Peer q;
    q.id = p.id;
    q.x = p.x;
    q.y = p.y;
    q.z = p.z;
    q.claim_lo = p.claim_lo;
    q.claim_hi = p.claim_hi;
    q.claim_dir = p.claim_dir;
    q.claim_stop = p.claim_stop;
    m->peers.push_back(q);
  }
}

void hd_mission_set_people(hd_mission* m, const hd_mover* people, int n) {
  m->tracking = true;
  m->movers.clear();
  for (int i = 0; i < n; ++i) {
    const hd_mover& p = people[i];
    Mover q;
    q.id = p.id;
    q.x = p.x;
    q.y = p.y;
    q.z = p.z;
    q.vx = p.vx;
    q.vy = p.vy;
    m->movers.push_back(q);
  }
}

void hd_assign_floors(const int32_t* floors, int n, int robots, double search_time, double stair_time,
                      int32_t* owner) {
  const std::vector<int> f(floors, floors + n);
  std::vector<int> o;
  if (search_time > 0.0 && stair_time > 0.0) {
    o = assign_floors(f, robots, search_time, stair_time);
  } else {
    o = assign_floors(f, robots);
  }
  for (int i = 0; i < n; ++i) owner[i] = o[i];
}

void hd_mission_step(hd_mission* m, const hd_input* in, hd_output* out) {
  std::vector<Detection> det;
  for (int i = 0; i < in->n_det; ++i) {
    const hd_detection& d = in->det[i];
    det.push_back({static_cast<Kind>(d.kind), d.x, d.y, d.z, d.size, d.track, d.upright != 0});
  }
  Input input;
  input.time = in->time;
  input.x = in->x;
  input.y = in->y;
  input.z = in->z;
  input.yaw = in->yaw;
  input.up_z = in->up_z;
  input.det = det.data();
  input.n_det = static_cast<int>(det.size());
  input.det_fresh = in->det_fresh != 0;
  input.peers = m->peers.data();
  input.n_peers = static_cast<int>(m->peers.size());
  input.movers = m->movers.data();
  input.n_movers = static_cast<int>(m->movers.size());
  input.tracking = m->tracking;
  const Output o = m->mission.step(input);
  out->vx = o.cmd.vx;
  out->vy = o.cmd.vy;
  out->wz = o.cmd.wz;
  out->pan = o.pan;
  out->tilt = o.tilt;
  out->goal_x = o.goal.x;
  out->goal_y = o.goal.y;
  out->spray = o.spray ? 1 : 0;
  out->state = static_cast<int>(o.state);
  out->floor = o.floor;
  out->target = o.target;
  out->viewpoints_done = o.viewpoints_done;
  out->viewpoints_total = o.viewpoints_total;
  out->claim_lo = o.claim_lo;
  out->claim_hi = o.claim_hi;
  out->claim_dir = o.claim_dir;
  out->claim_stop = o.claim_stop;
  out->waiting = o.waiting ? 1 : 0;
  out->waiting_person = o.waiting_person ? 1 : 0;
}

int hd_mission_objects(hd_mission* m, hd_object* out, int max) {
  const auto& objs = m->mission.objects();
  const int n = std::min(max, static_cast<int>(objs.size()));
  for (int i = 0; i < n; ++i) {
    const Object& o = objs[i];
    out[i] = {o.id, static_cast<int>(o.kind), o.floor, static_cast<int>(o.status),
              o.pos.x, o.pos.y, o.z, o.size, o.first_seen, o.last_seen, o.track, o.moving ? 1 : 0};
  }
  return static_cast<int>(objs.size());
}

int hd_mission_path(hd_mission* m, double* xy, int max_points) {
  const auto& path = m->mission.path();
  const int n = std::min(max_points, static_cast<int>(path.size()));
  for (int i = 0; i < n; ++i) {
    xy[2 * i] = path[i].x;
    xy[2 * i + 1] = path[i].y;
  }
  return n;
}

int hd_mission_viewpoints(hd_mission* m, int floor, hd_viewpoint* out, int max) {
  const auto v = m->mission.viewpoints(floor);
  const int n = std::min(max, static_cast<int>(v.size()));
  for (int i = 0; i < n; ++i) out[i] = {v[i].pos.x, v[i].pos.y, v[i].scan ? 1 : 0, v[i].state};
  return n;
}

int hd_mission_poll_event(hd_mission* m, hd_event* out) {
  Event e;
  if (!m->mission.poll_event(e)) return 0;
  *out = {static_cast<int>(e.type), e.floor, e.id, 0, e.x, e.y, e.time};
  return 1;
}

int hd_mission_clearance(hd_mission* m, int floor, float* out, int n) {
  const GridMap* map = m->mission.map(floor);
  if (map == nullptr || !map->valid() || n < map->size()) return 0;
  for (int i = 0; i < map->size(); ++i) out[i] = static_cast<float>(map->clearance(i));
  return map->size();
}

int hd_plan(int nx, int ny, double res, double x0, double y0, const uint8_t* occ, double radius, double sx,
            double sy, double gx, double gy, double* xy, int max_points) {
  const GridMap map(nx, ny, res, x0, y0, occ);
  PlanParams p;
  p.radius = radius;
  std::vector<Vec2> path;
  if (!plan(map, {sx, sy}, {gx, gy}, p, path)) return 0;
  const int n = std::min(max_points, static_cast<int>(path.size()));
  for (int i = 0; i < n; ++i) {
    xy[2 * i] = path[i].x;
    xy[2 * i + 1] = path[i].y;
  }
  return n;
}

double hd_aim_tilt(double d, double dz, double water_speed) { return Mission::aim_tilt(d, dz, water_speed); }

void hd_water_default_config(hd_water_config* c) {
  const WaterParams p;
  c->speed = p.speed;
  c->rate = p.rate;
  c->spread = p.spread;
  c->speed_jitter = p.speed_jitter;
  c->gravity = p.gravity;
  c->lifetime = p.lifetime;
  c->damage = p.damage;
  c->splash_life = p.splash_life;
  c->steam_life = p.steam_life;
  c->steam_rise = p.steam_rise;
  c->splash = p.splash;
  c->steam_every = p.steam_every;
  c->max_particles = p.max_particles;
  c->seed = p.seed;
}

hd_water* hd_water_create(const hd_water_config* c) {
  WaterParams p;
  p.speed = c->speed;
  p.rate = c->rate;
  p.spread = c->spread;
  p.speed_jitter = c->speed_jitter;
  p.gravity = c->gravity;
  p.lifetime = c->lifetime;
  p.damage = c->damage;
  p.splash_life = c->splash_life;
  p.steam_life = c->steam_life;
  p.steam_rise = c->steam_rise;
  p.splash = c->splash;
  p.steam_every = c->steam_every;
  p.max_particles = c->max_particles;
  p.seed = c->seed;
  return new hd_water(p);
}

void hd_water_destroy(hd_water* w) { delete w; }

int hd_water_add_fire(hd_water* w, double x, double y, double z, double radius, double height, double hp) {
  return w->jet.add_fire({x, y, z}, radius, height, hp);
}

double hd_water_fire_hp(hd_water* w, int id) {
  return id >= 0 && id < w->jet.fire_count() ? w->jet.fire(id).hp : 0.0;
}

void hd_water_set_fire_hp(hd_water* w, int id, double hp) {
  if (id >= 0 && id < w->jet.fire_count()) w->jet.set_fire_hp(id, hp);
}

int hd_water_begin(hd_water* w, double dt, int spraying, const double* nozzle, const double* dir, const double* vel,
                   double* seg, int max) {
  const int n = w->jet.begin(dt, spraying != 0, {nozzle[0], nozzle[1], nozzle[2]}, {dir[0], dir[1], dir[2]},
                             vel != nullptr ? Vec3{vel[0], vel[1], vel[2]} : Vec3{});
  for (int i = 0; i < std::min(n, max); ++i) {
    Vec3 a, b;
    w->jet.segment(i, a, b);
    double* s = seg + 6 * i;
    s[0] = a.x;
    s[1] = a.y;
    s[2] = a.z;
    s[3] = b.x;
    s[4] = b.y;
    s[5] = b.z;
  }
  return n;
}

void hd_water_end(hd_water* w, const double* fraction, const double* normal, int n) {
  // 선분 수가 맞지 않으면 (버퍼가 모자랐으면) 충돌이 없었던 것으로 친다
  const bool ok = n == w->jet.segment_count();
  w->jet.end(ok ? fraction : nullptr, ok ? normal : nullptr);
}

int hd_water_hit_fires(hd_water* w, int32_t* ids, int max) {
  const auto& hit = w->jet.hit_fires();
  const int n = std::min(max, static_cast<int>(hit.size()));
  for (int i = 0; i < n; ++i) ids[i] = hit[static_cast<std::size_t>(i)];
  return static_cast<int>(hit.size());
}

int hd_water_particles(hd_water* w, double* xyz, int32_t* kind, int max) {
  int n = 0;
  for (const Particle& q : w->jet.particles()) {
    if (!q.alive) continue;
    if (n < max) {
      xyz[3 * n] = q.pos.x;
      xyz[3 * n + 1] = q.pos.y;
      xyz[3 * n + 2] = q.pos.z;
      kind[n] = static_cast<int>(q.kind);
    }
    ++n;
  }
  return n;
}

void hd_water_get_stats(hd_water* w, hd_water_stats* out) {
  const WaterStats& s = w->jet.stats();
  out->fired = s.fired;
  out->hit_fire = s.hit_fire;
  out->hit_world = s.hit_world;
  out->expired = s.expired;
  out->spray_time = s.spray_time;
  out->on_target_time = s.on_target_time;
}

void hd_water_clear(hd_water* w) { w->jet.clear(); }

void hd_scout_default_config(hd_scout_config* c) {
  const ScoutConfig d;
  c->floors = d.floors;
  c->confirm = d.confirm;
  c->floor_height = d.floor_height;
  c->size_x = d.size_x;
  c->size_y = d.size_y;
  c->standoff = d.standoff;
  c->column = d.column;
  c->low = d.low;
  c->above_top = d.above_top;
  c->roof_height = d.roof_height;
  c->roof_hover = d.roof_hover;
  c->scan_speed = d.scan_speed;
  c->transit_speed = d.transit_speed;
  c->watch_distance = d.watch_distance;
  c->reach = d.reach;
  c->fire_merge = d.fire_merge;
  c->person_merge = d.person_merge;
  c->smoke_merge = d.smoke_merge;
  c->plume_merge = d.plume_merge;
}

hd_scout* hd_scout_create(const hd_scout_config* c) {
  ScoutConfig d;
  d.floors = c->floors;
  d.confirm = c->confirm;
  d.floor_height = c->floor_height;
  d.size_x = c->size_x;
  d.size_y = c->size_y;
  d.standoff = c->standoff;
  d.column = c->column;
  d.low = c->low;
  d.above_top = c->above_top;
  d.roof_height = c->roof_height;
  d.roof_hover = c->roof_hover;
  d.scan_speed = c->scan_speed;
  d.transit_speed = c->transit_speed;
  d.watch_distance = c->watch_distance;
  d.reach = c->reach;
  d.fire_merge = c->fire_merge;
  d.person_merge = c->person_merge;
  d.smoke_merge = c->smoke_merge;
  d.plume_merge = c->plume_merge;
  return new hd_scout(d);
}

void hd_scout_destroy(hd_scout* s) { delete s; }

void hd_scout_start(hd_scout* s, double pad_x, double pad_y, double time) { s->scout.start({pad_x, pad_y}, time); }

void hd_scout_step(hd_scout* s, const hd_scout_input* in, hd_scout_output* out) {
  s->det.clear();
  for (int i = 0; i < in->n_det; ++i) {
    const hd_scout_detection& d = in->det[i];
    ScoutDetection sd;
    sd.kind = static_cast<Kind>(d.kind);
    sd.x = d.x, sd.y = d.y, sd.z = d.z, sd.size = d.size;
    sd.floor = d.floor;
    sd.outside = d.outside != 0;
    sd.track = d.track;
    s->det.push_back(sd);
  }
  ScoutInput si;
  si.time = in->time;
  si.x = in->x, si.y = in->y, si.z = in->z;
  si.det = s->det.data();
  si.n_det = static_cast<int>(s->det.size());
  si.det_fresh = in->det_fresh != 0;
  const ScoutOutput o = s->scout.step(si);
  out->x = o.x, out->y = o.y, out->z = o.z;
  out->yaw = o.yaw;
  out->speed = o.speed;
  out->progress = o.progress;
  out->state = static_cast<int32_t>(o.state);
  out->leg = o.leg;
}

int hd_scout_sightings(hd_scout* s, hd_sighting* out, int max) {
  const auto& all = s->scout.sightings();
  const int n = std::min(static_cast<int>(all.size()), max);
  for (int i = 0; i < n; ++i) {
    const Sighting& g = all[static_cast<std::size_t>(i)];
    out[i] = {g.id, static_cast<int32_t>(g.kind), g.floor, g.outside ? 1 : 0, g.frames, g.confirmed ? 1 : 0,
              g.x, g.y, g.z, g.size, g.first_seen, g.last_seen, g.track, 0};
  }
  return n;
}

int hd_scout_fire_floors(hd_scout* s, int32_t* out, int max) {
  const std::vector<int> floors = s->scout.fire_floors();
  const int n = std::min(static_cast<int>(floors.size()), max);
  for (int i = 0; i < n; ++i) out[i] = floors[static_cast<std::size_t>(i)];
  return n;
}

int hd_scout_summary(hd_scout* s, hd_floor_summary* out, int max) {
  const std::vector<FloorSummary> all = s->scout.summary();
  const int n = std::min(static_cast<int>(all.size()), max);
  for (int i = 0; i < n; ++i) {
    const FloorSummary& f = all[static_cast<std::size_t>(i)];
    out[i] = {f.floor, f.fires, f.smokes, f.people, f.plumes, 0};
  }
  return n;
}

int hd_scout_poll_event(hd_scout* s, hd_event* out) {
  ScoutEvent e;
  if (!s->scout.poll_event(e)) return 0;
  out->type = static_cast<int32_t>(e.type);
  out->floor = e.floor;
  out->id = e.id;
  out->reserved = 0;
  out->x = e.x;
  out->y = e.y;
  out->time = e.time;
  return 1;
}

}  // extern "C"
