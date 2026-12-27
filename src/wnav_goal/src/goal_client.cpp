// Send one navigation goal and report what actually happened: the action's own result, and the
// distance between where the robot finished and where it was asked to go. The second number is the
// one that matters, because a goal can return SUCCEEDED while the robot stopped short.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/time.h"
#include "tf2_ros/transform_listener.h"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("goal_client");
  node->declare_parameter("goal_x", 1.5);
  node->declare_parameter("goal_y", 1.0);
  node->declare_parameter("tolerance_m", 0.35);
  node->declare_parameter("timeout_s", 180.0);
  const double goal_x = node->get_parameter("goal_x").as_double();
  const double goal_y = node->get_parameter("goal_y").as_double();
  const double tolerance = node->get_parameter("tolerance_m").as_double();
  const double timeout_s = node->get_parameter("timeout_s").as_double();

  // The plan the planner produced, so the report says whether the robot had to go round something
  // or whether the arena let it drive in a straight line. A path that equals the straight line in
  // an arena with a pillar between start and goal would mean the pillar is not in the map.
  double plan_length = -1.0;
  // Volatile, which is what the planner publishes. A transient-local subscription against a
  // volatile publisher is an incompatible pair: the subscription is created, discovers the
  // publisher, is told it will receive nothing, and the plan length comes back as -1 in a run that
  // otherwise succeeded.
  auto plan_sub = node->create_subscription<nav_msgs::msg::Path>(
    "plan", rclcpp::QoS(1),
    [&plan_length](const nav_msgs::msg::Path::SharedPtr msg) {
      // The first plan after the goal is the whole route. The planner republishes as the robot
      // advances, and the last one is the few decimetres left in front of it: a run that went
      // 4.65 m reported 0.271 m because this kept the last plan instead of the first.
      if (plan_length >= 0.0) {
        return;
      }
      double len = 0.0;
      for (size_t i = 1; i < msg->poses.size(); ++i) {
        const auto & a = msg->poses[i - 1].pose.position;
        const auto & b = msg->poses[i].pose.position;
        len += std::hypot(b.x - a.x, b.y - a.y);
      }
      plan_length = len;
    });

  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto listener = std::make_shared<tf2_ros::TransformListener>(*buffer);

  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
  if (!client->wait_for_action_server(std::chrono::seconds(180))) {
    RCLCPP_ERROR(node->get_logger(), "no navigate_to_pose action server after 180 s");
    return 2;
  }

  // Where the robot actually is, from the same transform the result is measured with, so the
  // straight-line number below is measured and not assumed.
  double start_x = 0.0, start_y = 0.0;
  for (int i = 0; i < 100; ++i) {
    try {
      const auto tf = buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
      start_x = tf.transform.translation.x;
      start_y = tf.transform.translation.y;
      break;
    } catch (const tf2::TransformException &) {
      rclcpp::spin_some(node);
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
  }

  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = node->now();
  goal.pose.pose.position.x = goal_x;
  goal.pose.pose.position.y = goal_y;
  goal.pose.pose.orientation.w = 1.0;

  RCLCPP_INFO(node->get_logger(), "goal %.3f %.3f in the map frame", goal_x, goal_y);
  auto sent = client->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node, sent, std::chrono::seconds(30)) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "the goal was not accepted in time");
    return 3;
  }
  auto handle = sent.get();
  if (!handle) {
    RCLCPP_ERROR(node->get_logger(), "the goal was rejected");
    return 4;
  }

  auto result = client->async_get_result(handle);
  if (rclcpp::spin_until_future_complete(node, result,
      std::chrono::duration<double>(timeout_s)) != rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "no result within %.0f s", timeout_s);
    return 5;
  }
  const int status = static_cast<int>(result.get().code);
  RCLCPP_INFO(node->get_logger(), "action status %d (4 is SUCCEEDED)", status);

  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    RCLCPP_ERROR(node->get_logger(), "no map -> base_link transform: %s", e.what());
    return 6;
  }
  const double dx = tf.transform.translation.x - goal_x;
  const double dy = tf.transform.translation.y - goal_y;
  const double err = std::hypot(dx, dy);
  const double straight = std::hypot(goal_x - start_x, goal_y - start_y);
  RCLCPP_INFO(node->get_logger(), "started at %.3f %.3f, finished at %.3f %.3f, %.3f m from the goal",
              start_x, start_y, tf.transform.translation.x, tf.transform.translation.y, err);
  RCLCPP_INFO(node->get_logger(), "plan_length %.3f m, straight_line %.3f m",
              plan_length, straight);
  RCLCPP_INFO(node->get_logger(),
              "RESULT status=%d final_x=%.3f final_y=%.3f error_m=%.3f tolerance_m=%.3f "
              "plan_length_m=%.3f straight_line_m=%.3f",
              status, tf.transform.translation.x, tf.transform.translation.y, err, tolerance,
              plan_length, straight);

  rclcpp::shutdown();
  if (status != 4) {
    return 8;
  }
  return err <= tolerance ? 0 : 7;
}
