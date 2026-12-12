// The enclosing NavigateToPose goal stays active across a traffic wait. Only
// the FollowPath handle is halted, resetting the controller's progress timer.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>

using Path = nav_msgs::msg::Path;
using Permission = std_msgs::msg::Int64MultiArray;
using Status = BT::NodeStatus;

class ReservedNavigation : public BT::ControlNode
{
public:
  ReservedNavigation(const std::string &name, const BT::NodeConfig &config)
  : ControlNode(name, config), node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    if (!getInput("replan_patience_seconds", replan_patience_) ||
        !std::isfinite(replan_patience_) || replan_patience_ < 0.) {
      throw BT::RuntimeError("replan_patience_seconds must be finite and nonnegative");
    }
    auto qos = rclcpp::QoS(1).transient_local();
    path_pub_ = node_->create_publisher<Path>("traffic_path", qos);
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    stationary_sub_ = node_->create_subscription<std_msgs::msg::Float64>("traffic_stopped_seconds", 1,
      [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        stationary_for_ = msg->data;
        motion_stamp_ = node_->now().seconds();
        motion_received_ = std::chrono::steady_clock::now();
        if (!(stationary_for_ >= .20)) { invalid_since_.reset(); }
      }, options);
    permission_ = node_->create_subscription<Permission>("traffic_permission", 1,
      [this](Permission::ConstSharedPtr msg) {
        if (msg->data.size() != 2) { return; }
        const auto id = msg->data[0];
        const auto first_pose = msg->data[1];
        if ((id != last_id_ && id != -last_id_) ||
          first_pose < 0 || static_cast<size_t>(first_pose) >= path_.poses.size())
        {
          return;
        }
        if (!granted_ && id > 0) { next_check_ = node_->now().seconds() + 1.; }
        granted_ = id > 0;
        resume_from_ = static_cast<size_t>(first_pose);
        last_reply_ = std::chrono::steady_clock::now();
      }, options);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("replan_patience_seconds", 8.0,
      "Simulation seconds of persistent invalidity before replacing a granted route")};
  }

  void halt() override
  {
    ControlNode::halt();
    clear();
  }

private:
  void clear()
  {
    granted_ = false;
    invalid_since_.reset();
    controller_failed_ = replacing_ = false;
    path_ = Path();
    path_pub_->publish(path_);
  }

  void advertise()
  {
    auto message = path_;
    message.header.stamp = rclcpp::Time(last_id_);
    // The advertised copy carries the originating navigation goal's stamp.
    // The original path and its headers still go to FollowPath.
    message.poses.front().header.stamp = goal_->header.stamp;
    path_pub_->publish(message);
  }

  void abandon_replacement()
  {
    haltChild(0);
    set_controller_path();
    invalid_since_.reset();
    replacing_ = false;
  }

  void set_controller_path()
  {
    // On resume Nav2 searches near the start of the submitted path. Hand it
    // the remaining original waypoints, not the already travelled route.
    // Keep two points at the end when available for final-heading tracking.
    const auto & poses = path_.poses;
    const auto max_start = poses.size() - std::min<size_t>(2, poses.size());
    Path remaining;
    remaining.header = path_.header;
    remaining.poses.assign(poses.begin() + std::min(resume_from_, max_start), poses.end());
    config().blackboard->set("path", remaining);
  }

  Status finish(Status result)
  {
    resetChildren();
    clear();
    return result;
  }

  Status tick() override
  {
    if (childrenCount() != 3) {
      throw BT::RuntimeError("ReservedNavigation requires planner, controller and path-validity children");
    }
    setStatus(Status::RUNNING);
    const auto goal = config().blackboard->get<geometry_msgs::msg::PoseStamped>("goal");
    if (goal_ && *goal_ != goal) {
      // Nav2 can preempt within the same tree instance while a robot yields.
      resetChildren();
      clear();
    }
    goal_ = goal;
    executor_.spin_some();
    const auto now = node_->now();
    // A coordinator can restart between receiving the transient path and
    // receiving the mission epoch. Re-advertise until this route is acknowledged.
    const auto wall_now = std::chrono::steady_clock::now();
    const double motion_age = now.seconds() - motion_stamp_;
    const bool stopped = std::isfinite(stationary_for_) && stationary_for_ >= .20 &&
      motion_age >= 0. && motion_age < .35 && wall_now-motion_received_ < std::chrono::milliseconds(600);
    config().blackboard->set("traffic_stationary", stopped);
    if (!path_.poses.empty() && wall_now - std::max(last_sent_, last_reply_) > std::chrono::milliseconds(500)) {
      advertise();
      last_sent_ = wall_now;
    }
    if (!path_.poses.empty() &&
        (!granted_ || wall_now - last_reply_ > std::chrono::milliseconds(600))) {
      granted_ = false;
      if (replacing_) { abandon_replacement(); }
      haltChild(1);
      haltChild(2);
      controller_failed_ = false;
      invalid_since_.reset();
      next_check_ = now.seconds() + 1.;
      return Status::RUNNING;
    }

    // Preview/selection plans never enter this node. Only advertise the plan
    // chosen by this NavigateToPose tree for its FollowPath action.
    const bool may_replan = stopped && stationary_for_ >= replan_patience_;
    if (controller_failed_) {
      return may_replan ? finish(Status::FAILURE) : Status::RUNNING;
    }
    if (replacing_ && !may_replan) { abandon_replacement(); }
    if (!stopped) {
      invalid_since_.reset();
      if (children_nodes_[2]->status() == Status::RUNNING) { haltChild(2); }
    }
    if (!path_.poses.empty() && !replacing_ && stopped && now.seconds() >= next_check_) {
      const auto valid = children_nodes_[2]->executeTick();
      if (valid != Status::RUNNING) {
        haltChild(2);
        next_check_ = now.seconds() + 1.;
      }
      if (valid == Status::SUCCESS) {
        invalid_since_.reset();
      } else if (valid == Status::FAILURE) {
        // Retain this grant through transient blockage. Only continuous
        // invalidity and a measured standstill may discard the path.
        if (!invalid_since_ || now.seconds() < *invalid_since_) {
          invalid_since_ = now.seconds();
        }
        if (now.seconds() - *invalid_since_ >= replan_patience_ && stationary_for_ >= replan_patience_) {
          haltChild(1);
          replacing_ = true;
        }
      }
    }
    if (path_.poses.empty() || replacing_) {
      auto result = children_nodes_[0]->executeTick();
      if (result == Status::RUNNING) { return result; }
      Path candidate;
      if (result == Status::SUCCESS) { candidate = config().blackboard->get<Path>("path"); }
      if (candidate.poses.empty()) {
        if (!replacing_) { return finish(Status::FAILURE); }
        // A temporary obstacle can also make a replacement impossible.
        // Keep the last reserved path and the mission goal during recovery.
        abandon_replacement();
        next_check_ = now.seconds() + 1.;
        return Status::RUNNING;
      }
      path_ = std::move(candidate);
      resume_from_ = 0;
      replacing_ = false;
      invalid_since_.reset();
      last_id_ = std::max<int64_t>(last_id_ + 1, now.nanoseconds());
      last_sent_ = wall_now;
      advertise();
      haltChild(0);
      granted_ = false;
      next_check_ = now.seconds() + 1.;
      return Status::RUNNING;
    }

    if (children_nodes_[1]->status() == Status::IDLE) { set_controller_path(); }
    auto result = children_nodes_[1]->executeTick();
    if (result == Status::FAILURE && !may_replan) {
      controller_failed_ = true;
      haltChild(1);
      return Status::RUNNING;
    }
    return result == Status::RUNNING ? result : finish(result);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Path>::SharedPtr path_pub_;
  rclcpp::Subscription<Permission>::SharedPtr permission_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr stationary_sub_;
  std::chrono::steady_clock::time_point motion_received_{};
  double stationary_for_{-1.}, motion_stamp_{0.};
  bool controller_failed_{false}, replacing_{false};
  Path path_;
  size_t resume_from_{0};
  std::optional<geometry_msgs::msg::PoseStamped> goal_;
  bool granted_{false};
  int64_t last_id_{0};
  double next_check_{0.}, replan_patience_{0.};
  std::optional<double> invalid_since_;
  std::chrono::steady_clock::time_point last_reply_{}, last_sent_{};
};

// A Sequence passes this gate once before invoking an alternate controller
// or clearing a costmap. Its subsequent forward motion is then uninterrupted.
class WaitForTrafficStandstill : public BT::ActionNodeBase
{
public:
  using ActionNodeBase::ActionNodeBase;
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return config().blackboard->get<bool>("traffic_stationary") ? Status::SUCCESS : Status::RUNNING;
  }
  void halt() override { resetStatus(); }
};

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<WaitForTrafficStandstill>("WaitForTrafficStandstill");
  factory.registerNodeType<ReservedNavigation>("ReservedNavigation");
}
