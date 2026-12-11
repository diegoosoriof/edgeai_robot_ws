#include <chrono>
#include <thread>

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>

using Path = nav_msgs::msg::Path;
using Permission = std_msgs::msg::Int64MultiArray;
using Status = BT::NodeStatus;

class Controller : public BT::StatefulActionNode
{
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override
  {
    paths.push_back(config().blackboard->get<Path>("path"));
    return Status::RUNNING;
  }
  Status onRunning() override
  {
    return config().blackboard->get<bool>("fail_control") ? Status::FAILURE : Status::RUNNING;
  }
  void onHalted() override { ++halts; }
  int halts{0};
  std::vector<Path> paths;
};

TEST(ReservationGate, LongWaitKeepsGoalAndPathAndRejectsLatePermission)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_gate", "/traffic_test");
  auto clock = node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(clock, 1000000000), RCL_RET_OK);
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);
  blackboard->set("fail_control", false);
  blackboard->set("goal", geometry_msgs::msg::PoseStamped{});
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(TRAFFIC_PLUGIN);
  int plans = 0;
  bool reject_replacement = false;
  factory.registerSimpleAction("Plan", [&](BT::TreeNode &) {
    Path path;
    if (reject_replacement) {
      blackboard->set("path", path);
      reject_replacement = false;
      return Status::FAILURE;
    }
    path.header.frame_id = "map";
    ++plans;
    path.poses.resize(4);
    for (size_t i = 0; i < path.poses.size(); ++i) {
      path.poses[i].pose.position.x = i + plans;
    }
    blackboard->set("path", path);
    return Status::SUCCESS;
  });
  bool path_valid = true;
  int checks = 0;
  factory.registerSimpleAction("CheckRoute", [&](BT::TreeNode &) {
    ++checks;
    return path_valid ? Status::SUCCESS : Status::FAILURE;
  });
  factory.registerNodeType<Controller>("Controller");
  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><ReservedNavigation replan_patience_seconds="4"><Plan/><Controller/><CheckRoute/>
      </ReservedNavigation></BehaviorTree></root>)", blackboard);
  auto controller = dynamic_cast<const Controller *>(tree.getNodesByPath<Controller>("*").at(0));
  std_msgs::msg::Header advertised;
  auto path_sub = node->create_subscription<Path>("traffic_path", rclcpp::QoS(1).transient_local(),
    [&](Path::ConstSharedPtr path) { advertised = path->header; });
  auto permissions = node->create_publisher<Permission>("traffic_permission", 1);

  auto motion = node->create_publisher<std_msgs::msg::Float64>("traffic_stopped_seconds", 1);
  auto tick_until = [&](auto predicate) {
    auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!predicate() && std::chrono::steady_clock::now() < until) {
      tree.tickExactlyOnce();
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return predicate();
  };
  ASSERT_TRUE(tick_until([&] { return advertised.frame_id == "map" && permissions->get_subscription_count(); }));
  Permission grant;
  grant.data = {rclcpp::Time(advertised.stamp).nanoseconds(), 0};
  permissions->publish(grant);
  ASSERT_TRUE(tick_until([&] { return controller->paths.size() == 1; }));
  Permission wait;
  wait.data = {-grant.data[0], 2};
  permissions->publish(wait);
  ASSERT_TRUE(tick_until([&] { return controller->halts == 1; }));

  // Advance 30 simulation seconds while the winner occupies the crossing.
  ASSERT_EQ(rcl_set_ros_time_override(clock, 31000000000LL), RCL_RET_OK);
  EXPECT_EQ(tree.tickExactlyOnce(), Status::RUNNING);
  EXPECT_EQ(plans, 1);
  EXPECT_EQ(controller->paths.size(), 1u);
  grant.data[1] = 2;
  permissions->publish(grant);
  ASSERT_TRUE(tick_until([&] { return controller->paths.size() == 2; }));
  const auto & original = controller->paths.front();
  auto remainder = original;
  remainder.poses.erase(remainder.poses.begin(), remainder.poses.begin() + 2);
  EXPECT_EQ(controller->paths.back(), remainder);
  EXPECT_EQ(plans, 1);

  geometry_msgs::msg::PoseStamped replacement;
  replacement.pose.position.x = 2.;
  blackboard->set("goal", replacement);
  ASSERT_TRUE(tick_until([&] { return plans == 2 && rclcpp::Time(advertised.stamp).nanoseconds() != grant.data[0] && advertised.frame_id == "map"; }));
  permissions->publish(grant);  // previous leg
  for (int i = 0; i < 10; ++i) {
    tree.tickExactlyOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(controller->paths.size(), 2u);
  grant.data = {rclcpp::Time(advertised.stamp).nanoseconds(), 0};
  permissions->publish(grant);
  EXPECT_TRUE(tick_until([&] { return controller->paths.size() == 3; }));
  auto at_second = [&](int sec, double quiet_for = 100.) {
    ASSERT_EQ(rcl_set_ros_time_override(clock, int64_t{sec} * 1000000000), RCL_RET_OK);
    std_msgs::msg::Float64 sample;
    sample.data = quiet_for;
    motion->publish(sample);
    EXPECT_EQ(tree.tickExactlyOnce(), Status::RUNNING);
    ASSERT_TRUE(tick_until([&] { return blackboard->get<bool>("traffic_stationary") == (quiet_for >= .20); }));
  };
  path_valid = false;
  at_second(32, -1.);
  at_second(42, -1.);
  EXPECT_EQ(checks, 0);  // A distant invalid path must not interrupt a moving robot.
  EXPECT_EQ(plans, 2);
  at_second(43);
  at_second(46);
  EXPECT_EQ(checks, 2);
  EXPECT_EQ(plans, 2);  // No replacement on a transient invalidation.
  path_valid = true;
  at_second(47);
  path_valid = false;
  at_second(48);
  at_second(49, -1.);  // Movement after an invalid sample cancels the timer.
  const int checks_in_motion = checks;
  at_second(55, -1.);
  EXPECT_EQ(checks, checks_in_motion);
  at_second(56, .3);
  EXPECT_EQ(plans, 2);  // A valid sample reset the grace period.

  wait.data = {-grant.data[0], 0};
  permissions->publish(wait);
  ASSERT_TRUE(tick_until([&] { return controller->halts == 3; }));
  const int checks_at_yield = checks;
  at_second(90);
  EXPECT_EQ(checks, checks_at_yield);
  EXPECT_EQ(plans, 2);  // Time spent yielding never consumes the four-second grace.
  permissions->publish(grant);
  ASSERT_TRUE(tick_until([&] { return controller->paths.size() == 4; }));
  EXPECT_EQ(controller->paths[2], controller->paths[3]);
  at_second(91);
  at_second(94);
  EXPECT_EQ(plans, 2);
  reject_replacement = true;
  at_second(95);
  EXPECT_FALSE(reject_replacement);
  EXPECT_EQ(plans, 2);
  EXPECT_EQ(blackboard->get<Path>("path"), controller->paths[3]);
  at_second(96);
  EXPECT_EQ(controller->paths.size(), 5u);
  at_second(100);
  EXPECT_EQ(plans, 3);  // Persistent invalidity on a granted route can replan.
  EXPECT_EQ(controller->paths.size(), 5u);  // Replacement still needs its own grant.
  ASSERT_TRUE(tick_until([&] { return rclcpp::Time(advertised.stamp).nanoseconds() != grant.data[0]
                                    && advertised.frame_id == "map"; }));
  grant.data = {rclcpp::Time(advertised.stamp).nanoseconds(), 3};
  permissions->publish(grant);
  ASSERT_TRUE(tick_until([&] { return controller->paths.size() == 6; }));
  ASSERT_EQ(controller->paths.back().poses.size(), 2u);
  EXPECT_EQ(controller->paths.back().poses.back().pose.position.x, 6.);
  at_second(101, -1.);
  blackboard->set("fail_control", true);
  at_second(102, -1.);
  at_second(103, -1.);
  at_second(104, .3);
  EXPECT_EQ(plans, 3);  // A failed control leg also waits for a measured stop.
  std_msgs::msg::Float64 quiet;
  quiet.data = 5.;
  motion->publish(quiet);
  Status result = Status::RUNNING;
  for (int i = 0; i < 50 && result == Status::RUNNING; ++i) {
    result = tree.tickExactlyOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_EQ(result, Status::FAILURE);
  tree.haltTree();
  rclcpp::shutdown();
}
