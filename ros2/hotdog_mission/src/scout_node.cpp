// Hotdog 정찰 · 배정 노드: 드론의 정찰 판단부(hotdog_core 의 Scout)를 ROS 2 토픽에 잇고, 드론이 찾은 화재 층을
// 로봇들에게 나눠 준다.
//
//   받는 것   hotdog1/building     건물 도면 (층 수, 층고, 바닥 크기, 미리 아는 화재 층). 한 번 받으면 정찰을 준비한다
//             drone/odom           드론 자세 (50 Hz). 받을 때마다 정찰 판단부를 한 걸음 돌린다
//             drone/detections     드론 카메라가 본 불 · 연기 · 사람 (정찰 중 5 Hz)
//             team/command         "start"            드론 정찰부터 로봇 출동까지 차례로 한다
//                                  "start drone"      드론 정찰만 시작한다
//                                  "start hotdogN"    그 로봇만 출동시킨다 (계획이 없으면 지금 아는 것으로 세운다)
//                                  "pause" | "resume" [drone | hotdogN]   모두 또는 하나를 잠깐 멈춘다 · 잇는다
//             /clock               모의 시간 (로봇을 차례로 출발시킬 때 쓴다)
//   내는 것   drone/goal           드론이 다음에 갈 자리 · 방향 · 속도 (비행 제어기가 받는다)
//             drone/status         정찰 상태, 진행, 화재 층, 본 것 목록 (5 Hz)
//             drone/events         불 · 연기 · 사람 보임, 화재 층 확인, 정찰 끝 같은 사건
//             team/plan            어느 로봇이 어느 층을 맡는지 (한 번)
//             hotdogN/mission/command   로봇의 임무 노드에 보내는 "start" | "pause" | "resume"
//
// 층 나누기는 hotdog_core 의 assign_floors 다 (한 프로세스로 돌릴 때 Team 이 부르는 것과 같은 함수).
// 가장 높은 층을 맡은 Hotdog1 이 먼저 출발하고, 나머지는 start_gap 초씩 뒤에 출발한다.
// scout 를 끄면 (scout:=false) 드론은 앉아 있고, 도면에 적힌 층(없으면 모든 층)을 나눠 준다.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/string.hpp>

#include "hotdog/mission.hpp"
#include "hotdog/scout.hpp"
#include "hotdog_msgs/msg/building.hpp"
#include "hotdog_msgs/msg/detection_array.hpp"
#include "hotdog_msgs/msg/drone_goal.hpp"
#include "hotdog_msgs/msg/mission_event.hpp"
#include "hotdog_msgs/msg/scout_sighting.hpp"
#include "hotdog_msgs/msg/scout_status.hpp"
#include "hotdog_msgs/msg/team_plan.hpp"

namespace {

using hotdog_msgs::msg::Building;
using hotdog_msgs::msg::DetectionArray;
using hotdog_msgs::msg::DroneGoal;
using hotdog_msgs::msg::MissionEvent;
using hotdog_msgs::msg::ScoutSighting;
using hotdog_msgs::msg::ScoutStatus;
using hotdog_msgs::msg::TeamPlan;

class ScoutNode : public rclcpp::Node {
 public:
  ScoutNode() : Node("hotdog_scout") {
    robots_ = std::max(1, static_cast<int>(declare_parameter<int>("robots", 2)));
    top_floor_ = static_cast<int>(declare_parameter<int>("top_floor", 0));       // 0 이면 꼭대기 층까지
    autostart_ = declare_parameter<bool>("autostart", true);
    scout_enabled_ = declare_parameter<bool>("scout", true);
    start_gap_ = declare_parameter<double>("start_gap", 3.0);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    building_sub_ = create_subscription<Building>(
        "hotdog1/building", latched, [this](const Building::SharedPtr msg) { on_building(*msg); });
    // 감지 구독을 odom 보다 먼저 만든다: 같은 틱의 감지가 먼저 들어간다
    detection_sub_ = create_subscription<DetectionArray>(
        "drone/detections", 10, [this](const DetectionArray::SharedPtr msg) { on_detections(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "drone/odom", 50, [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });
    command_sub_ = create_subscription<std_msgs::msg::String>(
        "team/command", 10, [this](const std_msgs::msg::String::SharedPtr msg) { on_command(msg->data); });
    clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", 10, [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
          on_clock(rclcpp::Time(msg->clock).seconds());
        });

    goal_pub_ = create_publisher<DroneGoal>("drone/goal", 10);
    status_pub_ = create_publisher<ScoutStatus>("drone/status", 10);
    event_pub_ = make_event_publisher();
    plan_pub_ = create_publisher<TeamPlan>("team/plan", latched);
    for (int i = 0; i < robots_; ++i) {
      robot_pubs_.push_back(create_publisher<std_msgs::msg::String>(
          "hotdog" + std::to_string(i + 1) + "/mission/command", 10));
    }
    RCLCPP_INFO(get_logger(), "건물 도면(hotdog1/building)을 기다립니다. 로봇 %d대, 정찰 %s.", robots_,
                scout_enabled_ ? "켬" : "끔");
  }

 private:
  rclcpp::Publisher<MissionEvent>::SharedPtr make_event_publisher() {
    return create_publisher<MissionEvent>("drone/events", rclcpp::QoS(500).reliable().transient_local());
  }

  void on_building(const Building& msg) {
    int floors = 0;
    for (const auto& f : msg.floors) floors = std::max(floors, f.floor);
    if (floors < 1) {
      RCLCPP_ERROR(get_logger(), "건물 도면에 층이 없습니다.");
      return;
    }
    if (ready_) {
      RCLCPP_INFO(get_logger(), "새 건물 도면을 받았습니다. 정찰과 배정을 처음부터 다시 준비합니다.");
      event_pub_.reset();
      event_pub_ = make_event_publisher();
    }
    hotdog::ScoutConfig cfg;
    cfg.floors = floors;
    if (msg.floor_height > 0.0) cfg.floor_height = msg.floor_height;
    if (msg.size_x > 0.0) cfg.size_x = msg.size_x;
    if (msg.size_y > 0.0) cfg.size_y = msg.size_y;
    scout_ = std::make_unique<hotdog::Scout>(cfg);
    floors_ = floors;
    preset_.assign(msg.target_floors.begin(), msg.target_floors.end());
    ready_ = true;
    started_ = scan_requested_ = dispatch_requested_ = paused_ = false;
    plan_made_ = false;
    plan_floors_.clear();
    plan_owner_.clear();
    pending_.clear();
    launches_.clear();
    launch_scheduled_ = false;
    manual_.clear();
    holding_ = false;
    sent_.assign(robots_, false);
    fresh_ = false;
    clock_seen_ = false;
    last_state_ = hotdog::ScoutState::Idle;
    ticks_ = 0;
    RCLCPP_INFO(get_logger(), "건물 도면을 받았습니다: %d개 층.", floors);
    std_msgs::msg::Header header;
    header.frame_id = "map";
    publish_status(header, hotdog::ScoutOutput{});
  }

  void on_detections(const DetectionArray& msg) {
    pending_.clear();
    for (const auto& d : msg.detections) {
      hotdog::ScoutDetection s;
      s.kind = static_cast<hotdog::Kind>(d.kind);
      s.x = d.position.x;
      s.y = d.position.y;
      s.z = d.position.z;
      s.size = d.size;
      s.floor = d.floor;
      s.outside = d.outside;
      s.track = d.track;
      pending_.push_back(s);
    }
    fresh_ = true;
  }

  static bool parse_robot(const std::string& word, int robots, int& index) {
    if (word.rfind("hotdog", 0) != 0 || word.size() <= 6) return false;
    try {
      index = std::stoi(word.substr(6)) - 1;
    } catch (const std::exception&) {
      return false;
    }
    return index >= 0 && index < robots;
  }

  void on_command(const std::string& command) {
    const auto space = command.find(' ');
    const std::string verb = command.substr(0, space);
    const std::string who = space == std::string::npos ? "" : command.substr(space + 1);
    int robot = -1;
    if (verb == "start") {
      if (who.empty()) {
        scan_requested_ = scout_enabled_;
        dispatch_requested_ = true;
        RCLCPP_INFO(get_logger(), scout_enabled_ ? "임무 개시: 드론 정찰부터 시작합니다." : "임무 개시: 로봇을 출동시킵니다.");
      } else if (who == "drone") {
        if (!scout_enabled_) {
          RCLCPP_WARN(get_logger(), "정찰을 꺼 둔 채로 띄웠습니다 (scout:=false).");
        } else {
          scan_requested_ = true;
        }
      } else if (parse_robot(who, robots_, robot)) {
        manual_.push_back(robot);
      } else {
        RCLCPP_WARN(get_logger(), "모르는 대상: %s", who.c_str());
      }
    } else if (verb == "pause" || verb == "resume") {
      const bool pause = verb == "pause";
      if (who.empty() || who == "drone") paused_ = pause;
      for (int i = 0; i < robots_; ++i) {
        if (who.empty() || (parse_robot(who, robots_, robot) && robot == i)) send(i, verb);
      }
    } else {
      RCLCPP_WARN(get_logger(), "모르는 명령: %s", command.c_str());
    }
  }

  void send(int robot, const std::string& text) {
    std_msgs::msg::String msg;
    msg.data = text;
    robot_pubs_[robot]->publish(msg);
  }

  // 수색할 층들을 로봇들에게 나눠 알린다. floors 가 비면 top_floor 까지의 모든 층이다.
  void make_plan(std::vector<int> floors, bool scouted, double time) {
    const int top = top_floor_ > 0 ? std::min(top_floor_, floors_) : floors_;
    std::sort(floors.begin(), floors.end());
    floors.erase(std::unique(floors.begin(), floors.end()), floors.end());
    floors.erase(std::remove_if(floors.begin(), floors.end(), [top](int f) { return f < 1 || f > top; }), floors.end());
    if (floors.empty()) {
      scouted = false;
      for (int f = 1; f <= top; ++f) floors.push_back(f);
    }
    plan_floors_ = floors;
    plan_owner_ = hotdog::assign_floors(floors, robots_);
    plan_made_ = true;
    TeamPlan plan;
    plan.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(time * 1e9)), RCL_ROS_TIME);
    plan.floors.assign(plan_floors_.begin(), plan_floors_.end());
    plan.owner.assign(plan_owner_.begin(), plan_owner_.end());
    plan.scouted = scouted;
    plan_pub_->publish(plan);
    std::string text;
    for (int i = 0; i < robots_; ++i) {
      text += (i ? ", Hotdog" : "Hotdog") + std::to_string(i + 1) + ":";
      bool any = false;
      for (std::size_t k = 0; k < plan_floors_.size(); ++k) {
        if (plan_owner_[k] == i) {
          text += " " + std::to_string(plan_floors_[k]) + "층";
          any = true;
        }
      }
      if (!any) text += " 없음";
    }
    RCLCPP_INFO(get_logger(), "팀 계획 (%s): %s", scouted ? "드론이 찾은 층" : "정찰 없이", text.c_str());
  }

  bool has_floors(int robot) const {
    return std::find(plan_owner_.begin(), plan_owner_.end(), robot) != plan_owner_.end();
  }

  std::vector<int> known_floors() const {
    return scout_ && scout_->scan_done() ? scout_->fire_floors() : preset_;
  }

  // 시뮬레이터의 틱마다: 계획을 세울 때가 됐는지, 출발시킬 로봇이 있는지 본다.
  void on_clock(double now) {
    if (!ready_) return;
    clock_seen_ = true;
    now_ = now;
    const bool scan_done = scout_ && scout_->scan_done();
    const bool go = autostart_ || dispatch_requested_;
    if (!plan_made_) {
      if (go && (scout_enabled_ ? scan_done : true)) make_plan(known_floors(), scan_done, now);
      else if (!manual_.empty()) make_plan(known_floors(), scan_done, now);
    }
    if (!plan_made_) return;
    if (go && launches_.empty() && !launch_scheduled_) {
      // 맡은 층이 있는 로봇들을 번호 순서로, start_gap 초씩 띄워 출발시킨다. 계획이 임무 노드에 먼저 닿도록
      // 첫 로봇도 조금 뒤에 보낸다
      int k = 0;
      for (int i = 0; i < robots_; ++i) {
        if (has_floors(i) && !sent_[i]) launches_.push_back({now + kPlanLead + k++ * start_gap_, i});
      }
      launch_scheduled_ = true;
    }
    for (int robot : manual_) {
      if (!sent_[robot]) launches_.push_back({now + kPlanLead, robot});
    }
    manual_.clear();
    for (auto it = launches_.begin(); it != launches_.end();) {
      if (now >= it->first - 1e-9) {
        if (!sent_[it->second]) {
          sent_[it->second] = true;
          send(it->second, "start");
          RCLCPP_INFO(get_logger(), "Hotdog%d 출동.", it->second + 1);
        }
        it = launches_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void on_odom(const nav_msgs::msg::Odometry& msg) {
    if (!ready_) return;
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    const auto& p = msg.pose.pose.position;
    DroneGoal goal;
    goal.stamp = msg.header.stamp;
    if (!started_) {
      if (!scout_enabled_ || !(autostart_ || scan_requested_)) {
        goal_pub_->publish(goal);                              // 앉아 있으라는 답 (시뮬레이터가 답을 기다리며 발을 맞춘다)
        if (ticks_++ % 10 == 0) publish_status(msg.header, hotdog::ScoutOutput{});
        return;
      }
      scout_->start({p.x, p.y}, t);
      started_ = true;
      RCLCPP_INFO(get_logger(), "정찰 시작: 이착륙장 (%.1f, %.1f)", p.x, p.y);
    }
    if (paused_) {
      // 잠깐 멈춤: 멈춘 자리에 떠 있는다
      if (!holding_) {
        hold_ = last_out_;
        hold_.x = p.x;
        hold_.y = p.y;
        hold_.z = p.z;
        holding_ = true;
      }
      fill(goal, hold_);
      goal_pub_->publish(goal);
      if (ticks_++ % 10 == 0) publish_status(msg.header, last_out_);
      return;
    }
    holding_ = false;

    hotdog::ScoutInput in;
    in.time = t;
    in.x = p.x;
    in.y = p.y;
    in.z = p.z;
    in.det = pending_.data();
    in.n_det = static_cast<int>(pending_.size());
    in.det_fresh = fresh_;
    const hotdog::ScoutOutput out = scout_->step(in);
    last_out_ = out;
    fresh_ = false;
    pending_.clear();
    fill(goal, out);
    goal_pub_->publish(goal);

    hotdog::ScoutEvent e;
    bool had_event = false;
    while (scout_->poll_event(e)) {
      MissionEvent ev;
      ev.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(e.time * 1e9)), RCL_ROS_TIME);
      ev.type = static_cast<uint8_t>(e.type);
      ev.floor = e.floor;
      ev.id = e.id;
      ev.x = e.x;
      ev.y = e.y;
      event_pub_->publish(ev);
      had_event = true;
    }
    const bool state_changed = out.state != last_state_;
    last_state_ = out.state;
    ++ticks_;
    if (had_event || state_changed || ticks_ % 10 == 0) publish_status(msg.header, out);
    // 시계가 없을 때(시뮬레이터가 /clock 을 내지 않을 때)에도 계획은 세운다
    if (!clock_seen_) on_clock(t);
  }

  static void fill(DroneGoal& goal, const hotdog::ScoutOutput& out) {
    goal.fly = out.state != hotdog::ScoutState::Idle;
    goal.position.x = out.x;
    goal.position.y = out.y;
    goal.position.z = out.z;
    goal.yaw = static_cast<float>(out.yaw);
    goal.speed = static_cast<float>(out.speed);
  }

  void publish_status(const std_msgs::msg::Header& header, const hotdog::ScoutOutput& out) {
    ScoutStatus s;
    s.header = header;
    s.state = static_cast<uint8_t>(out.state);
    s.started = started_;
    s.paused = paused_;
    s.scan_done = scout_->scan_done();
    s.scout = scout_enabled_;
    s.dispatch = autostart_ || dispatch_requested_;
    s.progress = static_cast<float>(out.progress);
    for (int f : scout_->fire_floors()) s.fire_floors.push_back(f);
    for (const hotdog::FloorSummary& f : scout_->summary()) {
      for (int v : {f.floor, f.fires, f.smokes, f.people, f.plumes}) s.summary.push_back(v);
    }
    for (const hotdog::Sighting& g : scout_->sightings()) {
      ScoutSighting m;
      m.id = g.id;
      m.kind = static_cast<uint8_t>(g.kind);
      m.floor = g.floor;
      m.outside = g.outside;
      m.confirmed = g.confirmed;
      m.position.x = g.x;
      m.position.y = g.y;
      m.position.z = g.z;
      m.size = static_cast<float>(g.size);
      m.frames = g.frames;
      m.track = g.track;
      s.sightings.push_back(m);
    }
    status_pub_->publish(s);
  }

  static constexpr double kPlanLead = 0.2;           // 계획을 낸 뒤 이만큼 있다가 "start" 를 보낸다 (s)

  int robots_ = 2;
  int top_floor_ = 0;
  bool autostart_ = true;
  bool scout_enabled_ = true;
  double start_gap_ = 3.0;

  std::unique_ptr<hotdog::Scout> scout_;
  bool ready_ = false;                 // 도면을 받았다
  int floors_ = 1;
  std::vector<int> preset_;            // 도면에 적힌, 미리 아는 화재 층
  bool started_ = false;               // 정찰을 시작했다
  bool scan_requested_ = false;
  bool dispatch_requested_ = false;    // "start": 정찰이 끝나면 로봇을 출동시킨다
  bool paused_ = false;
  bool holding_ = false;
  hotdog::ScoutOutput hold_, last_out_;
  std::vector<hotdog::ScoutDetection> pending_;
  bool fresh_ = false;
  hotdog::ScoutState last_state_ = hotdog::ScoutState::Idle;
  long ticks_ = 0;

  bool plan_made_ = false;
  std::vector<int> plan_floors_, plan_owner_;
  std::vector<std::pair<double, int>> launches_;     // (출발시킬 시각, 로봇 번호)
  bool launch_scheduled_ = false;
  std::vector<int> manual_;            // "start hotdogN" 으로 따로 출동시키라고 한 로봇들
  std::vector<bool> sent_;             // 그 로봇에게 "start" 를 보냈다
  bool clock_seen_ = false;
  double now_ = 0.0;

  rclcpp::Subscription<Building>::SharedPtr building_sub_;
  rclcpp::Subscription<DetectionArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Publisher<DroneGoal>::SharedPtr goal_pub_;
  rclcpp::Publisher<ScoutStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<MissionEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<TeamPlan>::SharedPtr plan_pub_;
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> robot_pubs_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScoutNode>());
  rclcpp::shutdown();
  return 0;
}
