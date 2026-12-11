// Hotdog 임무 노드: C++ 임무 상태기계(hotdog_core 의 Mission)를 ROS 2 토픽에 잇는다. 로봇마다 하나씩 띄운다.
//
// 토픽 이름은 노드의 네임스페이스 아래에 놓인다 (Hotdog1 은 /hotdog1, Hotdog2 는 /hotdog2).
//
//   받는 것   building          건물 도면 (층 지도, 살필 곳, 계단). 한 번 받으면 임무를 준비한다
//             odom              로봇 자세 (50 Hz). 받을 때마다 상태기계를 한 걸음 돌린다
//             detections        카메라가 본 불 · 연기 · 사람 (5 Hz)
//             people            둘레에 지금 보이는, 서 있거나 걷는 사람 (10 Hz). 임무는 이 사람들을 피해 간다
//             mission/command   "start" | "pause" | "resume"
//             /team/plan        어느 로봇이 어느 층을 맡는지 (정찰 · 배정 노드가 낸다). 시작하기 전에 받은 것만 쓴다
//             <다른 로봇>/peer             다른 로봇의 자리와 계단 차지 (50 Hz)
//             <다른 로봇>/mission/events   다른 로봇이 끈 불 (끄러 가던 불이면 그만둔다)
//   내는 것   cmd_vel           몸 기준 속도 명령 (보행 정책이 받는다)
//             cannon            물대포 팬 · 틸트, 물 on/off
//             peer              이 로봇의 자리와 계단 차지 (50 Hz)
//             mission/status    상태, 층, 찾은 물체 목록 (10 Hz)
//             mission/events    불 발견 · 꺼짐, 사람 발견, 층 도착 같은 사건
//             mission/path      지금 따라가는 경로 (2 Hz)
//
// 시간은 odom 의 시각을 그대로 쓴다. 그래서 시뮬레이션이 실제 시간보다 빠르거나 느려도 똑같이 동작한다.
// 다른 로봇의 소식은 그 로봇의 임무 노드에서 바로 온다. 시뮬레이터가 로봇을 번호 순서로 한 대씩 돌리므로
// (앞 로봇의 답을 받은 뒤에 다음 로봇의 odom 을 낸다) 뒤 로봇은 앞 로봇이 이번 틱에 정한 것을 본다.
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "hotdog/mission.hpp"
#include "hotdog_msgs/msg/building.hpp"
#include "hotdog_msgs/msg/cannon_command.hpp"
#include "hotdog_msgs/msg/detection_array.hpp"
#include "hotdog_msgs/msg/mission_event.hpp"
#include "hotdog_msgs/msg/mission_status.hpp"
#include "hotdog_msgs/msg/peer_state.hpp"
#include "hotdog_msgs/msg/person_array.hpp"
#include "hotdog_msgs/msg/team_plan.hpp"

namespace {

using hotdog_msgs::msg::Building;
using hotdog_msgs::msg::CannonCommand;
using hotdog_msgs::msg::DetectionArray;
using hotdog_msgs::msg::MissionEvent;
using hotdog_msgs::msg::MissionObject;
using hotdog_msgs::msg::MissionStatus;
using hotdog_msgs::msg::PeerState;
using hotdog_msgs::msg::PersonArray;
using hotdog_msgs::msg::TeamPlan;

class MissionNode : public rclcpp::Node {
 public:
  MissionNode() : Node("hotdog_mission") {
    top_floor_ = static_cast<int>(declare_parameter<int>("top_floor", 0));       // 0 이면 꼭대기 층까지
    return_home_ = declare_parameter<bool>("return_home", true);
    walk_speed_ = declare_parameter<double>("walk_speed", 0.0);                  // 0 이면 기본값
    water_speed_ = declare_parameter<double>("water_speed", 8.5);
    autostart_ = declare_parameter<bool>("autostart", true);
    robot_id_ = static_cast<int>(declare_parameter<int>("robot_id", 0));         // 0 부터. 서로 비킬 때 작은 쪽이 먼저다
    // 다른 로봇들의 네임스페이스 (예: ["/hotdog2"]). 비면 혼자 하는 임무다
    const auto peers = declare_parameter<std::vector<std::string>>("peers", std::vector<std::string>{});

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    // 구독은 만든 순서대로 처리된다. 같은 틱의 것이 같이 와 있으면 도면 · 계획 · 다른 로봇의 소식 · 감지 · 사람이
    // odom 보다 먼저 들어가야 하므로 그 순서로 만든다
    building_sub_ = create_subscription<Building>(
        "building", latched, [this](const Building::SharedPtr msg) { on_building(*msg); });
    plan_sub_ = create_subscription<TeamPlan>(
        "/team/plan", latched, [this](const TeamPlan::SharedPtr msg) { on_plan(*msg); });
    for (const std::string& ns : peers) {
      if (ns.empty()) continue;
      peer_subs_.push_back(create_subscription<PeerState>(
          ns + "/peer", 10, [this](const PeerState::SharedPtr msg) { on_peer(*msg); }));
    }
    detection_sub_ = create_subscription<DetectionArray>(
        "detections", 10, [this](const DetectionArray::SharedPtr msg) { on_detections(*msg); });
    people_sub_ = create_subscription<PersonArray>(
        "people", 10, [this](const PersonArray::SharedPtr msg) { on_people(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 50, [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });
    command_sub_ = create_subscription<std_msgs::msg::String>(
        "mission/command", 10, [this](const std_msgs::msg::String::SharedPtr msg) { on_command(msg->data); });
    for (const std::string& ns : peers) {
      if (ns.empty()) continue;
      peer_event_subs_.push_back(create_subscription<MissionEvent>(
          ns + "/mission/events", rclcpp::QoS(500).reliable().transient_local(),
          [this](const MissionEvent::SharedPtr msg) { on_peer_event(*msg); }));
    }

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    cannon_pub_ = create_publisher<CannonCommand>("cannon", 10);
    peer_pub_ = create_publisher<PeerState>("peer", 10);
    status_pub_ = create_publisher<MissionStatus>("mission/status", 10);
    event_pub_ = make_event_publisher();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("mission/path", 10);
    RCLCPP_INFO(get_logger(), "건물 도면(%s)을 기다립니다. 로봇 번호 %d, 다른 로봇 %zu대.",
                building_sub_->get_topic_name(), robot_id_, peers.size());
  }

 private:
  rclcpp::Publisher<MissionEvent>::SharedPtr make_event_publisher() {
    // 늦게 붙은 구독자(HUD)도 지나간 사건을 받도록 남겨 둔다
    return create_publisher<MissionEvent>("mission/events", rclcpp::QoS(500).reliable().transient_local());
  }

  void on_building(const Building& msg) {
    have_plan_ = false;                // 팀 계획은 도면 뒤에 온다. 전에 받은 것은 지난 실행의 것이다
    mine_.clear();
    if (mission_) {
      // 시뮬레이터를 다시 띄웠다: 임무를 처음부터 다시 한다. 지난 임무의 사건은 남겨 두지 않는다
      RCLCPP_INFO(get_logger(), "새 건물 도면을 받았습니다. 임무를 처음부터 다시 준비합니다.");
      mission_.reset();
      started_ = false;
      start_requested_ = false;
      paused_ = false;
      pending_.clear();
      movers_.clear();
      tracking_ = false;
      fresh_ = false;
      peers_.clear();
      last_state_ = hotdog::State::Idle;
      event_pub_.reset();
      event_pub_ = make_event_publisher();
    }
    hotdog::MissionConfig cfg;
    int floors = 0;
    for (const auto& f : msg.floors) floors = std::max(floors, f.floor);
    if (floors < 1) {
      RCLCPP_ERROR(get_logger(), "건물 도면에 층이 없습니다.");
      return;
    }
    cfg.floors = floors;
    cfg.top_floor = top_floor_ > 0 ? std::min(top_floor_, floors) : floors;
    cfg.return_home = return_home_;
    if (walk_speed_ > 0.0) cfg.walk_speed = walk_speed_;
    cfg.water_speed = water_speed_;
    cfg.stair_hold_up = msg.stair_hold_up;
    cfg.stair_hold_down = msg.stair_hold_down;
    cfg.id = robot_id_;
    auto mission = std::make_unique<hotdog::Mission>(cfg);
    for (const auto& f : msg.floors) {
      const std::size_t cells = static_cast<std::size_t>(f.width) * f.height;
      if (cells == 0 || f.occupied.size() != cells) {
        RCLCPP_ERROR(get_logger(), "%d층 지도의 크기가 맞지 않습니다.", f.floor);
        return;
      }
      const std::uint8_t* high = f.high.size() == cells ? f.high.data() : nullptr;
      mission->set_floor_map(f.floor, hotdog::GridMap(static_cast<int>(f.width), static_cast<int>(f.height),
                                                      f.resolution, f.origin_x, f.origin_y, f.occupied.data(), high));
      std::vector<hotdog::Viewpoint> points;
      for (std::size_t i = 0; i + 2 < f.viewpoints.size(); i += 3) {
        points.push_back({{f.viewpoints[i], f.viewpoints[i + 1]}, f.viewpoints[i + 2] != 0.0, 0});
      }
      mission->set_viewpoints(f.floor, points);
    }
    const auto& s = msg.stairs;
    mission->set_stairs({s[0], s[1]}, {s[2], s[3]}, {s[4], s[5]}, {s[6], s[7]});
    const auto& z = msg.stair_zone;
    if (z[2] > z[0] && z[3] > z[1]) mission->set_stair_zone({z[0], z[1]}, {z[2], z[3]});
    mine_.assign(msg.target_floors.begin(), msg.target_floors.end());
    mission->set_targets(mine_);
    mission->set_home({msg.home_x, msg.home_y});
    floor_height_ = msg.floor_height > 0.0 ? msg.floor_height : 2.7;
    floors_ = floors;
    mission_ = std::move(mission);
    RCLCPP_INFO(get_logger(), "건물 도면을 받았습니다: %d개 층, %d층까지 수색%s.", floors, cfg.top_floor,
                cfg.return_home ? " 후 복귀" : "");
    // 도면을 받았다고 알린다 (아직 시작 전인 상태). 시뮬레이터는 이것을 보고 나서 첫 odom 을 보낸다
    std_msgs::msg::Header header;
    header.frame_id = "map";
    publish_status(header, hotdog::Output{});
  }

  // 팀 계획: 내가 맡을 층과 다른 로봇이 맡을 층. 임무를 시작한 뒤에는 바꾸지 않는다
  void on_plan(const TeamPlan& msg) {
    if (!mission_ || started_) return;
    std::vector<int> mine, others;
    for (std::size_t i = 0; i < msg.floors.size() && i < msg.owner.size(); ++i) {
      (msg.owner[i] == robot_id_ ? mine : others).push_back(msg.floors[i]);
    }
    have_plan_ = true;
    mine_ = mine;
    mission_->set_targets(mine);
    mission_->set_peer_floors(others);
    std::string text;
    for (int f : mine) text += (text.empty() ? "" : ", ") + std::to_string(f) + "층";
    RCLCPP_INFO(get_logger(), "팀 계획을 받았습니다: %s.", mine.empty() ? "맡은 층 없음 (출입구 앞에서 기다린다)" : text.c_str());
  }

  void on_peer(const PeerState& msg) {
    hotdog::Peer p;
    p.id = msg.id;
    p.x = msg.position.x;
    p.y = msg.position.y;
    p.z = msg.position.z;
    p.claim_lo = msg.claim_lo;
    p.claim_hi = msg.claim_hi;
    p.claim_dir = msg.claim_dir;
    p.claim_stop = msg.claim_stop;
    peers_[msg.id] = p;
  }

  // 다른 로봇이 불을 껐다: 내가 알던 불이면 꺼진 것으로 적고, 끄러 가던 중이면 그만둔다
  void on_peer_event(const MissionEvent& msg) {
    if (msg.type != static_cast<uint8_t>(hotdog::EventType::FireOut)) return;
    if (!mission_ || !started_ || last_state_ == hotdog::State::Done || last_state_ == hotdog::State::Failed) return;
    mission_->note_fire_out(msg.floor, {msg.x, msg.y}, msg.size > 0.0f ? msg.size : 0.5);
  }

  void on_detections(const DetectionArray& msg) {
    pending_.clear();
    for (const auto& d : msg.detections) {
      pending_.push_back({static_cast<hotdog::Kind>(d.kind), d.position.x, d.position.y, d.position.z, d.size,
                          d.track, d.upright});
    }
    fresh_ = true;
  }

  // 지금 보이는 사람들. 다음 목록이 올 때까지 틱마다 이 목록을 쓴다
  void on_people(const PersonArray& msg) {
    tracking_ = true;
    movers_.clear();
    for (const auto& p : msg.people) {
      movers_.push_back({p.id, p.position.x, p.position.y, p.position.z, p.vx, p.vy});
    }
  }

  void on_command(const std::string& command) {
    if (command == "start") {
      if (have_plan_ && mine_.empty()) {
        RCLCPP_INFO(get_logger(), "맡은 층이 없어 출발하지 않습니다.");
      } else {
        start_requested_ = true;
      }
    } else if (command == "pause" || command == "resume") {
      paused_ = command == "pause";
      if (mission_) mission_->set_paused(paused_);
      RCLCPP_INFO(get_logger(), paused_ ? "임무를 잠깐 멈춥니다." : "임무를 이어 갑니다.");
    } else {
      RCLCPP_WARN(get_logger(), "모르는 명령: %s", command.c_str());
    }
  }

  void on_odom(const nav_msgs::msg::Odometry& msg) {
    if (!mission_) return;
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    const auto& p = msg.pose.pose.position;
    const auto& q = msg.pose.pose.orientation;
    PeerState me;                      // 다른 로봇들에게: 시작 전이나 다 마친 뒤에도 길 위의 장애물이라 늘 알린다
    me.stamp = msg.header.stamp;
    me.id = robot_id_;
    me.position = p;
    if (!started_) {
      if (!(autostart_ && !(have_plan_ && mine_.empty())) && !start_requested_) {
        peer_pub_->publish(me);
        // "start" 명령을 기다리는 중: 서 있으라는 답은 틱마다 보낸다 (시뮬레이터가 답을 기다리며 발을 맞춘다)
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        CannonCommand idle;
        idle.stamp = msg.header.stamp;
        cannon_pub_->publish(idle);
        if (ticks_++ % 5 == 0) publish_status(msg.header, hotdog::Output{});
        return;
      }
      const int floor = std::clamp(static_cast<int>(std::lround((p.z - 0.3) / floor_height_)) + 1, 1, floors_);
      mission_->start(floor, {p.x, p.y}, t);
      if (paused_) mission_->set_paused(true);
      started_ = true;
      RCLCPP_INFO(get_logger(), "임무 시작: %d층 (%.1f, %.1f)", floor, p.x, p.y);
    }

    hotdog::Input in;
    in.time = t;
    in.x = p.x;
    in.y = p.y;
    in.z = p.z;
    in.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    in.up_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);          // 몸통 위쪽 축의 z 성분
    in.det = pending_.data();
    in.n_det = static_cast<int>(pending_.size());
    in.det_fresh = fresh_;
    in.movers = movers_.data();
    in.n_movers = static_cast<int>(movers_.size());
    in.tracking = tracking_;
    peer_list_.clear();
    for (const auto& [id, peer] : peers_) peer_list_.push_back(peer);
    in.peers = peer_list_.data();
    in.n_peers = static_cast<int>(peer_list_.size());
    const hotdog::Output out = mission_->step(in);
    me.claim_lo = out.claim_lo;
    me.claim_hi = out.claim_hi;
    me.claim_dir = out.claim_dir;
    me.claim_stop = out.claim_stop;
    peer_pub_->publish(me);            // 명령보다 먼저 낸다: 시뮬레이터가 답을 받고 다음 로봇을 돌릴 때는 이미 가 있다
    fresh_ = false;                                          // 인식 결과는 한 번만 넣는다
    pending_.clear();

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = out.cmd.vx;
    cmd.linear.y = out.cmd.vy;
    cmd.angular.z = out.cmd.wz;
    cmd_pub_->publish(cmd);
    CannonCommand cannon;
    cannon.stamp = msg.header.stamp;
    cannon.pan = static_cast<float>(out.pan);
    cannon.tilt = static_cast<float>(out.tilt);
    cannon.spray = out.spray;
    cannon_pub_->publish(cannon);

    hotdog::Event e;
    bool had_event = false;
    while (mission_->poll_event(e)) {
      MissionEvent ev;
      ev.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(e.time * 1e9)), RCL_ROS_TIME);
      ev.type = static_cast<uint8_t>(e.type);
      ev.floor = e.floor;
      ev.id = e.id;
      ev.x = e.x;
      ev.y = e.y;
      if (e.type == hotdog::EventType::FireOut) {
        for (const hotdog::Object& o : mission_->objects()) {
          if (o.kind == hotdog::Kind::Fire && o.id == e.id) ev.size = static_cast<float>(o.size);
        }
      }
      event_pub_->publish(ev);
      had_event = true;
    }
    const bool state_changed = out.state != last_state_;
    last_state_ = out.state;
    ++ticks_;
    if (had_event || state_changed || ticks_ % 5 == 0) publish_status(msg.header, out);
    if (state_changed || ticks_ % 25 == 0) publish_path(msg.header);
    if (state_changed && (out.state == hotdog::State::Done || out.state == hotdog::State::Failed)) {
      RCLCPP_INFO(get_logger(), out.state == hotdog::State::Done ? "임무 완료." : "임무 실패.");
    }
  }

  void publish_status(const std_msgs::msg::Header& header, const hotdog::Output& out) {
    MissionStatus s;
    s.header = header;
    s.state = static_cast<uint8_t>(out.state);
    s.started = started_;
    s.paused = paused_;
    s.floor = out.floor;
    s.target = out.target;
    s.viewpoints_done = out.viewpoints_done;
    s.viewpoints_total = out.viewpoints_total;
    s.goal.x = out.goal.x;
    s.goal.y = out.goal.y;
    s.waiting_person = out.waiting_person;
    s.waiting = out.waiting;
    s.robot = robot_id_;
    s.target_floors.assign(mine_.begin(), mine_.end());
    for (const hotdog::Object& o : mission_->objects()) {
      MissionObject m;
      m.id = o.id;
      m.kind = static_cast<uint8_t>(o.kind);
      m.floor = o.floor;
      m.status = static_cast<uint8_t>(o.status);
      m.position.x = o.pos.x;
      m.position.y = o.pos.y;
      m.position.z = o.z;
      m.size = static_cast<float>(o.size);
      m.first_seen = o.first_seen;
      m.last_seen = o.last_seen;
      m.track = o.track;
      m.moving = o.moving;
      s.objects.push_back(m);
    }
    status_pub_->publish(s);
  }

  void publish_path(const std_msgs::msg::Header& header) {
    nav_msgs::msg::Path path;
    path.header = header;
    for (const hotdog::Vec2& p : mission_->path()) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    path_pub_->publish(path);
  }

  int top_floor_ = 0;
  bool return_home_ = true;
  double walk_speed_ = 0.0;
  double water_speed_ = 8.5;
  bool autostart_ = true;
  int robot_id_ = 0;

  std::unique_ptr<hotdog::Mission> mission_;
  double floor_height_ = 2.7;
  int floors_ = 1;
  bool started_ = false;
  bool start_requested_ = false;
  bool paused_ = false;
  std::vector<hotdog::Detection> pending_;
  std::vector<hotdog::Mover> movers_;
  bool tracking_ = false;              // hotdog/people 을 한 번이라도 받았다 (사람 추적기가 있다)
  bool fresh_ = false;
  bool have_plan_ = false;             // 팀 계획을 받았다 (mine_ 이 비면 맡은 층이 없는 것이다)
  std::vector<int> mine_;              // 맡은 층 (계획이 없으면 도면에 적힌 층)
  std::map<int, hotdog::Peer> peers_;  // 다른 로봇들의 가장 최근 소식
  std::vector<hotdog::Peer> peer_list_;
  hotdog::State last_state_ = hotdog::State::Idle;
  long ticks_ = 0;

  rclcpp::Subscription<Building>::SharedPtr building_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<DetectionArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<PersonArray>::SharedPtr people_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<TeamPlan>::SharedPtr plan_sub_;
  std::vector<rclcpp::Subscription<PeerState>::SharedPtr> peer_subs_;
  std::vector<rclcpp::Subscription<MissionEvent>::SharedPtr> peer_event_subs_;
  rclcpp::Publisher<PeerState>::SharedPtr peer_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<CannonCommand>::SharedPtr cannon_pub_;
  rclcpp::Publisher<MissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<MissionEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
