// Send one navigation goal and report what actually happened: the action's own result, and the
// distance between where the robot finished and where it was asked to go. The second number is the
// one that matters, because a goal can return SUCCEEDED while the robot stopped short.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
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

  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto listener = std::make_shared<tf2_ros::TransformListener>(*buffer);

  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
  if (!client->wait_for_action_server(std::chrono::seconds(60))) {
    RCLCPP_ERROR(node->get_logger(), "no navigate_to_pose action server after 60 s");
    return 2;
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
  RCLCPP_INFO(node->get_logger(), "action status %d", status);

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
  RCLCPP_INFO(node->get_logger(), "finished at %.3f %.3f, %.3f m from the goal",
              tf.transform.translation.x, tf.transform.translation.y, err);

  rclcpp::shutdown();
  return err <= tolerance ? 0 : 7;
}
