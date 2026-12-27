#ifndef WNAV_DRIVER_WNAVDRIVER_HPP
#define WNAV_DRIVER_WNAVDRIVER_HPP

// The Webots controller API in C only. The C++ classes cannot be mixed with the C functions in one
// controller, and the driver calls the C functions, so including the C++ headers here is a warning
// and a trap at the same time.
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/lidar.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <memory>
#include <string>
#include <unordered_map>

#include "wnav_driver/DifferentialDrive.hpp"

#include "webots_ros2_driver/PluginInterface.hpp"
#include "webots_ros2_driver/WebotsNode.hpp"

namespace wnav_driver
{
//: the drive this plugin implements: two driven wheels, a wheel radius and a track width, and
//: differential kinematics between them. Every number it reports is derived from those three and
//: from the wheel angles Webots actually integrates, so the odometry is the robot's own estimate
//: and not the simulator's ground truth.
class WnavDriver : public webots_ros2_driver::PluginInterface
{
public:
  void init(webots_ros2_driver::WebotsNode * node,
            std::unordered_map<std::string, std::string> & parameters) override;
  void step() override;

private:
  void onCmdVel(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void publishOdometry(double dt);
  void publishScan();

  webots_ros2_driver::WebotsNode * mNode = nullptr;
  WbDeviceTag mLeftMotor = 0, mRightMotor = 0;
  WbDeviceTag mLeftSensor = 0, mRightSensor = 0;
  WbDeviceTag mLidar = 0;

  // The wheel radius, the track and the motor's ceiling, and the arithmetic between a body twist
  // and the wheels. Kept in one struct so the same numbers cannot disagree with each other.
  DifferentialDrive mDrive;
  DifferentialDrive::Pose mPose{0.0, 0.0, 0.0};

  double mLeftLast = 0.0, mRightLast = 0.0;
  bool mHaveLast = false;
  double mLeftCmd = 0.0, mRightCmd = 0.0;
  double mLastStepTime = 0.0;
  double mLastScanTime = 0.0;

  // Diagnostics: how many steps the driver has been given, and how many messages it managed to
  // publish. A plugin whose init() runs and whose step() is never called looks exactly like a
  // plugin that publishes nothing, and the difference decides what to fix.
  long mStepCount = 0;
  long mCmdCount = 0;
  long mOdomCount = 0;
  long mScanCount = 0;
  int mSkipReasons = 0;

  std::string mOdomFrame = "odom";
  std::string mBaseFrame = "base_link";

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr mCmdVelSub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr mOdomPub;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr mScanPub;
  //: The simulation's clock. Webots is the only thing that knows how much time has passed, so the
  //: driver publishes it, and every node that runs with use_sim_time follows this topic.
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr mClockPub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> mTfBroadcaster;
  //: base_link -> lidar_link, the one transform the robot's geometry fixes. The driver publishes it
  //: itself so the frame chain has one owner and does not depend on a second node being up.
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mStaticTf;
  double mLidarZ = 0.075;
};
}  // namespace wnav_driver

#endif
