// Copyright 2026 Tarun Tom
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Frontier explorer: picks frontiers on slam_toolbox's /map, scores them with a wavefront
// over the global costmap and sends them to Nav2 (NavigateToPose). When nothing reachable
// is left (or the time limit runs out) it returns to its start pose and saves the map
// (nav2 map_saver) and the pose graph (slam_toolbox). It never arms: start needs
// diff_drive_controller active, and disarm or /estop stops it.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "riggu_exploration/frontier.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "slam_toolbox/srv/serialize_pose_graph.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "yaml-cpp/yaml.h"

namespace riggu_exploration
{

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Trigger = std_srvs::srv::Trigger;
using visualization_msgs::msg::Marker;

namespace
{

std::vector<Point> load_polygon(const std::string & path)
{
  std::vector<Point> polygon;
  if (path.empty()) {
    return polygon;
  }
  YAML::Node root = YAML::LoadFile(path);
  YAML::Node points = root.IsMap() ? root["polygon"] : root;
  if (!points || !points.IsSequence()) {
    throw std::runtime_error(path + ": expected a list of [x, y] (or polygon: [[x, y], ...])");
  }
  for (const auto & p : points) {
    if (!p.IsSequence() || p.size() != 2) {
      throw std::runtime_error(path + ": every vertex must be [x, y]");
    }
    polygon.push_back({p[0].as<double>(), p[1].as<double>()});
  }
  if (polygon.size() < 3) {
    throw std::runtime_error(path + ": a polygon needs at least 3 vertices");
  }
  return polygon;
}

std::string default_map_dir()
{
  if (const char * dir = std::getenv("RIGGU_MAP_DIR"); dir && *dir) {
    return dir;
  }
  const char * home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/riggu_maps";
}

std::string timestamp_name()
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "explore_%Y%m%d_%H%M%S", &tm);
  return buf;
}

geometry_msgs::msg::Point to_msg(const Point & p, double z = 0.05)
{
  geometry_msgs::msg::Point m;
  m.x = p.x;
  m.y = p.y;
  m.z = z;
  return m;
}

std_msgs::msg::ColorRGBA color(float r, float g, float b, float a = 1.0F)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

}  // namespace

class Explorer : public rclcpp::Node
{
public:
  Explorer()
  : Node("explorer"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    toggle_({}, 1.0)
  {
    global_frame_ = declare_parameter("global_frame", std::string("map"));
    robot_frame_ = declare_parameter("robot_frame", std::string("base_footprint"));
    replan_period_ = declare_parameter("replan_period", 2.0);
    params_.occupied_threshold = declare_parameter("occupied_threshold", 65);
    params_.min_frontier_size = declare_parameter("min_frontier_size", 0.3);
    // 0: unset (explore.launch.py sets the cost at the footprint's circumscribed radius)
    const int64_t max_cost = declare_parameter("max_cost", 0);
    params_.max_cost = static_cast<uint8_t>(max_cost > 0 && max_cost < 254 ? max_cost : 253);
    if (max_cost <= 0) {
      RCLCPP_WARN(get_logger(), "max_cost unset: 253 (inscribed); goals may hug walls");
    }
    params_.size_weight = declare_parameter("size_weight", 0.5);
    params_.goal_search_radius = declare_parameter("goal_search_radius", 0.3);
    params_.escape_distance = declare_parameter("escape_distance", 0.5);
    blacklist_.radius = declare_parameter("blacklist_radius", 0.5);
    switch_margin_ = declare_parameter("switch_margin", 1.0);
    progress_timeout_ = declare_parameter("progress_timeout", 30.0);
    progress_distance_ = declare_parameter("progress_distance", 0.1);
    confirmations_ = declare_parameter("no_frontier_confirmations", 2);
    time_limit_ = declare_parameter("time_limit", 1200.0);
    bounds_.max_radius = declare_parameter("max_radius", 0.0);
    bounds_.polygon = load_polygon(declare_parameter("bounds_file", std::string("")));
    return_to_start_ = declare_parameter("return_to_start", true);
    return_attempts_ = declare_parameter("return_attempts", 3);
    map_dir_ = declare_parameter("map_dir", std::string(""));
    map_name_ = declare_parameter("map_name", std::string(""));
    save_free_thresh_ = declare_parameter("save_free_thresh", 0.25);
    save_occupied_thresh_ = declare_parameter("save_occupied_thresh", 0.65);
    require_armed_ = declare_parameter("require_armed", true);
    controller_ = declare_parameter("controller", std::string("diff_drive_controller"));
    // button indices live in riggu_teleop/config/joy_generic.yaml (explorer section)
    const auto buttons = declare_parameter("toggle_buttons", rclcpp::PARAMETER_INTEGER_ARRAY);
    const double hold = declare_parameter("toggle_hold", 1.0);
    if (buttons.get_type() == rclcpp::PARAMETER_INTEGER_ARRAY) {
      const auto values = buttons.get<std::vector<int64_t>>();
      toggle_ = HoldToggle(std::vector<int>(values.begin(), values.end()), hold);
    }
    if (!toggle_.configured()) {
      RCLCPP_WARN(get_logger(), "no toggle_buttons: the pad can't start/stop exploration");
    }

    state_pub_ = create_publisher<std_msgs::msg::String>(
      "~/state", rclcpp::QoS(1).transient_local().reliable());
    saved_pub_ = create_publisher<std_msgs::msg::String>(
      "~/saved_map", rclcpp::QoS(1).transient_local().reliable());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/frontiers", 1);

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      declare_parameter("map_topic", std::string("/map")), latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {on_map(*msg);});
    costmap_sub_ = create_subscription<nav2_msgs::msg::Costmap>(
      declare_parameter("costmap_topic", std::string("/global_costmap/costmap_raw")), latched,
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {on_costmap(*msg);});
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10, [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) {on_joy(*msg);});
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data && active()) {
          stop("estop");
        }
      });

    start_srv_ = create_service<Trigger>(
      "~/start", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr res) {
        res->message = start();
        res->success = res->message.empty();
        if (res->success) {
          res->message = "exploring";
        }
      });
    stop_srv_ = create_service<Trigger>(
      "~/stop", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr res) {
        res->success = active();
        res->message = res->success ? "stopped" : "not running (" + state_name() + ")";
        if (res->success) {
          stop("stop service");
        }
      });

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    list_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
      declare_parameter("controller_manager",
        std::string("/controller_manager")) + "/list_controllers");
    save_client_ = create_client<nav2_msgs::srv::SaveMap>("/map_saver/save_map");
    serialize_client_ = create_client<slam_toolbox::srv::SerializePoseGraph>(
      "/slam_toolbox/serialize_map");

    replan_timer_ = create_wall_timer(
      std::chrono::duration<double>(replan_period_), [this] {tick();});
    arm_timer_ = create_wall_timer(500ms, [this] {poll_armed();});
    publish_state();
    RCLCPP_INFO(
      get_logger(), "idle: start with the pad (armed) or ~/start; max_radius %.1f m, %zu-vertex "
      "polygon, time limit %.0f s", bounds_.max_radius, bounds_.polygon.size(), time_limit_);
  }

private:
  enum class State {Idle, Exploring, Returning, Saving, Done};

  std::string state_name() const
  {
    switch (state_) {
      case State::Idle: return "idle";
      case State::Exploring: return "exploring";
      case State::Returning: return "returning";
      case State::Saving: return "saving";
      case State::Done: return "done";
    }
    return "unknown";
  }

  bool active() const {return state_ == State::Exploring || state_ == State::Returning;}

  void set_state(State s)
  {
    state_ = s;
    publish_state();
  }

  void publish_state()
  {
    std_msgs::msg::String msg;
    msg.data = state_name();
    state_pub_->publish(msg);
  }

  // ---- inputs ----

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    map_.width = static_cast<int>(msg.info.width);
    map_.height = static_cast<int>(msg.info.height);
    map_.resolution = msg.info.resolution;
    map_.origin = {msg.info.origin.position.x, msg.info.origin.position.y};
    map_.data = msg.data;
    have_map_ = true;
  }

  void on_costmap(const nav2_msgs::msg::Costmap & msg)
  {
    costmap_.width = static_cast<int>(msg.metadata.size_x);
    costmap_.height = static_cast<int>(msg.metadata.size_y);
    costmap_.resolution = msg.metadata.resolution;
    costmap_.origin = {msg.metadata.origin.position.x, msg.metadata.origin.position.y};
    costmap_.data = msg.data;
    have_costmap_ = true;
  }

  void on_joy(const sensor_msgs::msg::Joy & msg)
  {
    const double now = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!toggle_.update(msg.buttons, now)) {
      return;
    }
    if (active()) {
      stop("pad");
      return;
    }
    const std::string error = start();
    if (!error.empty()) {
      RCLCPP_WARN(get_logger(), "pad start ignored: %s", error.c_str());
    }
  }

  void poll_armed()
  {
    if (arm_request_pending_) {
      if ((std::chrono::steady_clock::now() - arm_request_time_) < 5s) {
        return;
      }
      list_client_->prune_pending_requests();  // controller_manager went away mid-request
      arm_request_pending_ = false;
    }
    if (!rclcpp::ok() || !list_client_->service_is_ready()) {
      return;
    }
    arm_request_pending_ = true;
    arm_request_time_ = std::chrono::steady_clock::now();
    list_client_->async_send_request(
      std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(),
      [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture f) {
        arm_request_pending_ = false;
        bool armed = false;
        for (const auto & c : f.get()->controller) {
          armed = armed || (c.name == controller_ && c.state == "active");
        }
        const bool was = armed_.value_or(false);
        armed_ = armed;
        if (was && !armed && active() && require_armed_) {
          stop("disarmed");
        }
      });
  }

  // With `yaw`, also the robot's heading in the global frame.
  std::optional<Point> robot_pose(double * yaw = nullptr)
  {
    try {
      const auto t = tf_buffer_.lookupTransform(global_frame_, robot_frame_, tf2::TimePointZero);
      if (yaw) {
        const auto & q = t.transform.rotation;
        *yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      }
      return Point{t.transform.translation.x, t.transform.translation.y};
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no robot pose: %s", e.what());
      return std::nullopt;
    }
  }

  // ---- start / stop / finish ----

  // Empty on success, else why it can't start.
  std::string start()
  {
    if (active() || state_ == State::Saving) {
      return "already " + state_name();
    }
    if (require_armed_ && !armed_.value_or(false)) {
      return controller_ + " is not active (arm with the pad first)";
    }
    double yaw = 0.0;
    const auto pose = robot_pose(&yaw);
    if (!pose) {
      return "no " + global_frame_ + " -> " + robot_frame_ + " transform yet";
    }
    if (!nav_client_->action_server_is_ready()) {
      return "Nav2 navigate_to_pose is not up";
    }
    start_pose_ = *pose;
    start_yaw_ = yaw;
    start_time_ = now();
    bounds_.center = *pose;
    blacklist_.points.clear();
    no_frontier_count_ = 0;
    goal_.reset();
    set_state(State::Exploring);
    RCLCPP_INFO(get_logger(), "exploring from (%.2f, %.2f)", pose->x, pose->y);
    tick();
    return "";
  }

  void stop(const std::string & why)
  {
    RCLCPP_WARN(get_logger(), "stopped (%s) while %s", why.c_str(), state_name().c_str());
    cancel_goal();
    set_state(State::Idle);
  }

  void finish(const std::string & why)
  {
    RCLCPP_INFO(
      get_logger(), "exploration finished: %s (%.0f s)", why.c_str(),
      (now() - start_time_).seconds());
    if (return_to_start_) {
      return_tries_ = 1;
      set_state(State::Returning);
      send_goal(*start_pose_, start_yaw_);
      RCLCPP_INFO(
        get_logger(), "returning to (%.2f, %.2f, %.0f deg)", start_pose_->x, start_pose_->y,
        start_yaw_ * 180 / M_PI);
    } else {
      cancel_goal();
      save();
    }
  }

  // ---- Nav2 goals ----

  // Frontier goals head along the approach (robot -> goal): the C1 sees all around, and
  // turning on the spot at a goal next to a wall is what MPPI is worst at. The return goal
  // passes the start heading, so the robot ends as it started.
  void send_goal(const Point & goal, std::optional<double> heading = std::nullopt)
  {
    double yaw = 0.0;
    if (heading) {
      yaw = *heading;
    } else if (const auto robot = robot_pose()) {
      yaw = std::atan2(goal.y - robot->y, goal.x - robot->x);
    }
    const uint64_t seq = ++goal_seq_;
    active_seq_ = seq;
    stopped_seq_.reset();
    goal_ = goal;
    best_progress_ = std::numeric_limits<double>::infinity();
    last_progress_ = now();

    NavigateToPose::Goal msg;
    msg.pose.header.frame_id = global_frame_;
    msg.pose.header.stamp = now();
    msg.pose.pose.position.x = goal.x;
    msg.pose.pose.position.y = goal.y;
    msg.pose.pose.orientation.z = std::sin(yaw / 2);
    msg.pose.pose.orientation.w = std::cos(yaw / 2);

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this, seq](GoalHandle::SharedPtr handle) {
        if (!handle) {
          on_result(seq, rclcpp_action::ResultCode::ABORTED);
        } else if (seq == active_seq_) {
          goal_handle_ = handle;
        } else if (stopped_seq_ == seq) {
          nav_client_->async_cancel_goal(handle);  // stopped before it was accepted
        }  // else a newer goal preempts it
      };
    options.result_callback = [this, seq](const GoalHandle::WrappedResult & result) {
        on_result(seq, result.code);
      };
    nav_client_->async_send_goal(msg, options);
  }

  // Stops the robot: cancels our goal (by handle; a cancel-all would also hit other
  // clients' goals). Only for stop/finish without return: when switching goals, the new one
  // preempts the old in bt_navigator, and a cancel racing that preemption aborts both.
  void cancel_goal()
  {
    if (goal_handle_) {
      nav_client_->async_cancel_goal(goal_handle_);
    } else if (active_seq_ != 0) {
      stopped_seq_ = active_seq_;  // not accepted yet: cancel it when it is
    }
    goal_handle_.reset();
    drop_goal();
  }

  // Forgets the goal (its result is ignored); Nav2 keeps it until the next goal preempts it.
  void drop_goal()
  {
    active_seq_ = 0;
    goal_.reset();
  }

  void on_result(uint64_t seq, rclcpp_action::ResultCode code)
  {
    if (seq != active_seq_) {
      return;  // preempted by a newer goal, or cancelled by stop()
    }
    active_seq_ = 0;
    goal_handle_.reset();
    const bool ok = code == rclcpp_action::ResultCode::SUCCEEDED;
    if (state_ == State::Returning) {
      if (!ok && return_tries_ < return_attempts_) {
        ++return_tries_;
        RCLCPP_WARN(
          get_logger(), "return to start failed; attempt %ld of %ld", return_tries_,
          return_attempts_);
        send_goal(*start_pose_, start_yaw_);
        return;
      }
      if (!ok) {
        RCLCPP_WARN(get_logger(), "return to start failed; saving anyway");
      }
      goal_.reset();
      save();
      return;
    }
    if (state_ != State::Exploring || !goal_) {
      return;
    }
    // Failed goals, and reached ones (whatever frontier is still next to them can't be
    // seen from there), are not tried again.
    blacklist_.add(*goal_);
    RCLCPP_INFO(
      get_logger(), "goal (%.2f, %.2f) %s; %zu blacklisted", goal_->x, goal_->y,
      ok ? "reached" : "failed", blacklist_.points.size());
    goal_.reset();
    tick();
  }

  // ---- the exploration loop ----

  void tick()
  {
    if (state_ != State::Exploring) {
      return;
    }
    if ((now() - start_time_).seconds() >= time_limit_) {
      finish("time limit");
      return;
    }
    if (!have_map_ || !have_costmap_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for /map and costmap");
      return;
    }
    const auto robot = robot_pose();
    if (!robot) {
      return;
    }
    if (goal_) {
      check_stuck(*robot);
    }

    auto frontiers = find_frontiers(map_, params_, bounds_, blacklist_);
    const auto distances = wavefront(
      costmap_, *robot, params_.max_cost, params_.escape_distance);
    score_frontiers(frontiers, costmap_, distances, params_, bounds_, blacklist_);
    publish_markers(frontiers);

    if (frontiers.empty() || !frontiers.front().reachable) {
      if (++no_frontier_count_ >= confirmations_) {
        finish(frontiers.empty() ? "no frontiers left" : "no reachable frontier left");
      }
      return;
    }
    no_frontier_count_ = 0;
    const Frontier & best = frontiers.front();
    if (goal_) {
      // keep the current goal while its frontier exists and nothing is clearly better
      for (const Frontier & f : frontiers) {
        if (f.reachable && near(f, *goal_)) {
          if (best.score >= f.score - switch_margin_) {
            return;
          }
          break;
        }
      }
    }
    RCLCPP_INFO(
      get_logger(), "frontier %.1f m long, %.1f m away -> goal (%.2f, %.2f)", best.size,
      best.distance, best.goal.x, best.goal.y);
    send_goal(best.goal);
  }

  bool near(const Frontier & f, const Point & goal) const
  {
    const double r = params_.goal_search_radius + 2 * map_.resolution;
    return std::any_of(
      f.cells.begin(), f.cells.end(), [&](const Point & c) {
        return std::hypot(c.x - goal.x, c.y - goal.y) <= r;
      });
  }

  // Drops (and blacklists) the goal if the robot hasn't closed in on it for a while.
  void check_stuck(const Point & robot)
  {
    const double d = std::hypot(robot.x - goal_->x, robot.y - goal_->y);
    if (d < best_progress_ - progress_distance_) {
      best_progress_ = d;
      last_progress_ = now();
      return;
    }
    if ((now() - last_progress_).seconds() < progress_timeout_) {
      return;
    }
    RCLCPP_WARN(
      get_logger(), "no progress to (%.2f, %.2f) for %.0f s: blacklisted", goal_->x, goal_->y,
      progress_timeout_);
    blacklist_.add(*goal_);
    drop_goal();  // tick() sends another frontier, which preempts it
  }

  // ---- saving ----

  std::string unique_base(const std::string & dir)
  {
    const std::string name = map_name_.empty() ? timestamp_name() : map_name_;
    std::string base = dir + "/" + name;
    for (int n = 2; std::filesystem::exists(base + ".yaml") ||
      std::filesystem::exists(base + ".posegraph"); ++n)
    {
      base = dir + "/" + name + "_" + std::to_string(n);
    }
    return base;
  }

  void save()
  {
    set_state(State::Saving);
    const std::string dir = map_dir_.empty() ? default_map_dir() : map_dir_;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::string base = unique_base(std::filesystem::absolute(dir, ec).string());
    if (!save_client_->wait_for_service(2s)) {
      RCLCPP_ERROR(get_logger(), "/map_saver/save_map not available: map not saved");
      serialize(base);
      return;
    }
    auto req = std::make_shared<nav2_msgs::srv::SaveMap::Request>();
    req->map_topic = "/map";
    req->map_url = base;
    req->image_format = "pgm";
    req->map_mode = "trinary";
    req->free_thresh = static_cast<float>(save_free_thresh_);
    req->occupied_thresh = static_cast<float>(save_occupied_thresh_);
    save_client_->async_send_request(
      req, [this, base](rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedFuture f) {
        if (f.get()->result) {
          RCLCPP_INFO(get_logger(), "map saved: %s.yaml", base.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "map_saver failed for %s", base.c_str());
        }
        serialize(base);
      });
  }

  void serialize(const std::string & base)
  {
    if (!serialize_client_->wait_for_service(2s)) {
      RCLCPP_ERROR(get_logger(), "/slam_toolbox/serialize_map not available: no pose graph");
      saved(base);
      return;
    }
    auto req = std::make_shared<slam_toolbox::srv::SerializePoseGraph::Request>();
    req->filename = base;
    serialize_client_->async_send_request(
      req, [this, base](rclcpp::Client<slam_toolbox::srv::SerializePoseGraph>::SharedFuture f) {
        if (f.get()->result == slam_toolbox::srv::SerializePoseGraph::Response::RESULT_SUCCESS) {
          RCLCPP_INFO(get_logger(), "pose graph saved: %s.posegraph", base.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "slam_toolbox could not serialize %s", base.c_str());
        }
        saved(base);
      });
  }

  void saved(const std::string & base)
  {
    std_msgs::msg::String msg;
    msg.data = base;
    saved_pub_->publish(msg);
    set_state(State::Done);
    RCLCPP_INFO(
      get_logger(), "done; localize: ros2 launch riggu_navigation localization.launch.py "
      "map:=%s.yaml", base.c_str());
  }

  // ---- RViz ----

  void publish_markers(const std::vector<Frontier> & frontiers)
  {
    visualization_msgs::msg::MarkerArray array;
    Marker clear;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);
    const auto stamp = now();
    auto marker = [&](const std::string & ns, int id, int type) {
        Marker m;
        m.header.frame_id = global_frame_;
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.pose.orientation.w = 1.0;
        return m;
      };
    int id = 0;
    for (size_t k = 0; k < frontiers.size(); ++k) {
      const Frontier & f = frontiers[k];
      Marker m = marker("frontiers", id++, Marker::CUBE_LIST);
      m.scale.x = m.scale.y = map_.resolution;
      m.scale.z = 0.02;
      m.color = !f.reachable ? color(0.5F, 0.5F, 0.5F) :
        k == 0 ? color(0.1F, 0.9F, 0.1F) : color(1.0F, 0.6F, 0.0F);
      for (const Point & c : f.cells) {
        m.points.push_back(to_msg(c, 0.02));
      }
      array.markers.push_back(m);
    }
    if (!blacklist_.points.empty()) {
      Marker m = marker("blacklist", 0, Marker::SPHERE_LIST);
      m.scale.x = m.scale.y = m.scale.z = 2 * blacklist_.radius;
      m.color = color(0.3F, 0.3F, 0.3F, 0.3F);
      for (const Point & p : blacklist_.points) {
        m.points.push_back(to_msg(p, 0.0));
      }
      array.markers.push_back(m);
    }
    if (goal_) {
      Marker m = marker("goal", 0, Marker::SPHERE);
      m.pose.position = to_msg(*goal_, 0.1);
      m.scale.x = m.scale.y = m.scale.z = 0.15;
      m.color = color(0.1F, 0.4F, 1.0F);
      array.markers.push_back(m);
    }
    if (bounds_.center && bounds_.max_radius > 0.0) {
      Marker m = marker("bounds", 0, Marker::LINE_STRIP);
      m.scale.x = 0.03;
      m.color = color(1.0F, 0.2F, 0.2F);
      for (int a = 0; a <= 72; ++a) {
        const double t = a * 2 * M_PI / 72;
        m.points.push_back(
          to_msg(
            {bounds_.center->x + bounds_.max_radius * std::cos(t),
              bounds_.center->y + bounds_.max_radius * std::sin(t)}));
      }
      array.markers.push_back(m);
    }
    if (bounds_.polygon.size() >= 3) {
      Marker m = marker("bounds", 1, Marker::LINE_STRIP);
      m.scale.x = 0.03;
      m.color = color(1.0F, 0.2F, 0.2F);
      for (const Point & p : bounds_.polygon) {
        m.points.push_back(to_msg(p));
      }
      m.points.push_back(to_msg(bounds_.polygon.front()));
      array.markers.push_back(m);
    }
    marker_pub_->publish(array);
  }

  // parameters
  std::string global_frame_;
  std::string robot_frame_;
  double replan_period_{2.0};
  SearchParams params_;
  double switch_margin_{1.0};
  double progress_timeout_{30.0};
  double progress_distance_{0.1};
  int64_t confirmations_{2};
  double time_limit_{1200.0};
  bool return_to_start_{true};
  int64_t return_attempts_{3};
  int64_t return_tries_{0};
  std::string map_dir_;
  std::string map_name_;
  double save_free_thresh_{0.25};
  double save_occupied_thresh_{0.65};
  bool require_armed_{true};
  std::string controller_;

  // state
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  HoldToggle toggle_;
  Bounds bounds_;
  Blacklist blacklist_;
  OccupancyGrid map_;
  CostGrid costmap_;
  bool have_map_{false};
  bool have_costmap_{false};
  State state_{State::Idle};
  std::optional<bool> armed_;
  bool arm_request_pending_{false};
  std::chrono::steady_clock::time_point arm_request_time_;
  std::optional<Point> start_pose_;
  double start_yaw_{0.0};
  rclcpp::Time start_time_;
  std::optional<Point> goal_;
  uint64_t goal_seq_{0};
  uint64_t active_seq_{0};
  GoalHandle::SharedPtr goal_handle_;
  std::optional<uint64_t> stopped_seq_;
  double best_progress_{0.0};
  rclcpp::Time last_progress_;
  int64_t no_frontier_count_{0};

  // ROS interfaces
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr saved_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_;
  rclcpp::Service<Trigger>::SharedPtr stop_srv_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client_;
  rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedPtr save_client_;
  rclcpp::Client<slam_toolbox::srv::SerializePoseGraph>::SharedPtr serialize_client_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
  rclcpp::TimerBase::SharedPtr arm_timer_;
};

}  // namespace riggu_exploration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<riggu_exploration::Explorer>());
  } catch (const rclcpp::exceptions::RCLError & e) {
    // a timer or response racing SIGINT: requests fail once the context is shut down
    if (rclcpp::ok()) {
      throw;
    }
  }
  rclcpp::shutdown();
  return 0;
}
