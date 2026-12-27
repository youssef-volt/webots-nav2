#include "wnav_driver/WnavDriver.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <webots/device.h>
#include <webots/robot.h>

#include <cmath>

namespace wnav_driver
{
namespace
{
double clampTo(double v, double lim)
{
  return v > lim ? lim : (v < -lim ? -lim : v);
}
}  // namespace

void WnavDriver::init(webots_ros2_driver::WebotsNode * node,
                      std::unordered_map<std::string, std::string> & parameters)
{
  mNode = node;

  auto number = [&parameters](const std::string & key, double fallback) {
      auto it = parameters.find(key);
      return it == parameters.end() ? fallback : std::stod(it->second);
    };
  mWheelRadius = number("wheel_radius", mWheelRadius);
  mTrack = number("track", mTrack);
  mMaxWheelSpeed = number("max_wheel_speed", mMaxWheelSpeed);

  // The devices are named in the world file. A missing one is a build-time mistake in the model,
  // not something to paper over at run time, so it is reported loudly.
  // What the simulator actually calls its devices, printed before anything is looked up by name.
  // A motor that the world names and the controller cannot find is otherwise a silent zero.
  const int device_count = wb_robot_get_number_of_devices();
  for (int i = 0; i < device_count; ++i) {
    const WbDeviceTag tag = wb_robot_get_device_by_index(i);
    RCLCPP_INFO(mNode->get_logger(), "device %d: '%s'", i, wb_device_get_name(tag));
  }

  mLeftMotor = wb_robot_get_device("left_motor");
  mRightMotor = wb_robot_get_device("right_motor");
  mLeftSensor = wb_robot_get_device("left_position_sensor");
  mRightSensor = wb_robot_get_device("right_position_sensor");
  mLidar = wb_robot_get_device("lidar");

  if (!mLeftMotor || !mRightMotor || !mLeftSensor || !mRightSensor) {
    RCLCPP_ERROR(mNode->get_logger(),
                 "the world must name left_motor, right_motor, left_position_sensor and "
                 "right_position_sensor");
  }
  // The first reading after enabling a sensor is NaN in Webots, and a NaN written into the last
  // angle poisons every integration after it. The last angles start at zero and the first sample is
  // taken on the first step, when the sensor has a value.
  if (mLeftSensor) wb_position_sensor_enable(mLeftSensor, wb_robot_get_basic_time_step());
  if (mRightSensor) wb_position_sensor_enable(mRightSensor, wb_robot_get_basic_time_step());
  mLeftLast = 0.0;
  mRightLast = 0.0;
  mHaveLast = false;
  if (mLidar) {
    wb_lidar_enable(mLidar, 64);
  } else {
    RCLCPP_WARN(mNode->get_logger(), "no lidar in the world: /scan will stay silent");
  }

  mCmdVelSub = mNode->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/cmd_vel", rclcpp::QoS(1).reliable(),
    std::bind(&WnavDriver::onCmdVel, this, std::placeholders::_1));
  mOdomPub = mNode->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
  mScanPub = mNode->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::QoS(1));
  mTfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*mNode);

  mLastStepTime = wb_robot_get_time();
  RCLCPP_INFO(mNode->get_logger(), "drive up: wheel_radius %.4f m, track %.4f m",
              mWheelRadius, mTrack);
}

void WnavDriver::onCmdVel(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  // Differential kinematics: the two wheel speeds that give this body twist, clamped to what the
  // motors can do. The clamp is the point - a command the robot cannot follow is not silently
  // scaled into something that looks like it was followed.
  const double v = msg->twist.linear.x;
  const double w = msg->twist.angular.z;
  mLeftCmd = clampTo((v - w * mTrack / 2.0) / mWheelRadius, mMaxWheelSpeed);
  mRightCmd = clampTo((v + w * mTrack / 2.0) / mWheelRadius, mMaxWheelSpeed);
  if (mLeftMotor) wb_motor_set_velocity(mLeftMotor, mLeftCmd);
  if (mRightMotor) wb_motor_set_velocity(mRightMotor, mRightCmd);
}

void WnavDriver::publishOdometry(double dt)
{
  if (!mLeftSensor || !mRightSensor) return;
  const double left = wb_position_sensor_get_value(mLeftSensor);
  const double right = wb_position_sensor_get_value(mRightSensor);
  if (!std::isfinite(left) || !std::isfinite(right)) return;   // not enabled yet
  if (!mHaveLast) {
    mLeftLast = left;
    mRightLast = right;
    mHaveLast = true;
    return;
  }
  const double dl = (left - mLeftLast) * mWheelRadius;
  const double dr = (right - mRightLast) * mWheelRadius;
  mLeftLast = left;
  mRightLast = right;

  // Midpoint integration of the two wheel arcs, which is exact for a circular arc and the reason
  // this does not simply add the average distance along the current heading.
  const double ds = 0.5 * (dl + dr);
  const double dtheta = (dr - dl) / mTrack;
  mX += ds * std::cos(mYaw + 0.5 * dtheta);
  mY += ds * std::sin(mYaw + 0.5 * dtheta);
  mYaw += dtheta;

  const auto stamp = mNode->get_clock()->now();
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = mOdomFrame;
  odom.child_frame_id = mBaseFrame;
  odom.pose.pose.position.x = mX;
  odom.pose.pose.position.y = mY;
  odom.pose.pose.orientation.z = std::sin(mYaw / 2.0);
  odom.pose.pose.orientation.w = std::cos(mYaw / 2.0);
  // The body twist this loop actually commanded, not the one it was asked for.
  const double v = 0.5 * (mLeftCmd + mRightCmd) * mWheelRadius;
  odom.twist.twist.linear.x = v;
  odom.twist.twist.angular.z = (mRightCmd - mLeftCmd) * mWheelRadius / mTrack;
  mOdomPub->publish(odom);

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = mOdomFrame;
  tf.child_frame_id = mBaseFrame;
  tf.transform.translation.x = mX;
  tf.transform.translation.y = mY;
  tf.transform.rotation.z = std::sin(mYaw / 2.0);
  tf.transform.rotation.w = std::cos(mYaw / 2.0);
  mTfBroadcaster->sendTransform(tf);
  (void)dt;
}

void WnavDriver::publishScan()
{
  if (!mLidar) return;
  const int width = wb_lidar_get_horizontal_resolution(mLidar);
  const float * ranges = wb_lidar_get_range_image(mLidar);
  if (!ranges || width <= 0) return;
  const double t = wb_robot_get_time();
  if (t <= 0.0) return;

  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp = mNode->get_clock()->now();
  scan.header.frame_id = "lidar_link";
  scan.angle_min = static_cast<float>(wb_lidar_get_fov(mLidar) * -0.5);
  scan.angle_increment = static_cast<float>(wb_lidar_get_fov(mLidar) / width);
  scan.angle_max = static_cast<float>(scan.angle_min + scan.angle_increment * (width - 1));
  scan.range_min = static_cast<float>(wb_lidar_get_min_range(mLidar));
  scan.range_max = static_cast<float>(wb_lidar_get_max_range(mLidar));
  scan.ranges.resize(width);
  for (int i = 0; i < width; ++i) {
    const float r = ranges[i];
    // Webots returns inf for a beam that hit nothing; a LaserScan says that with range_max.
    scan.ranges[i] = std::isfinite(r) ? r : scan.range_max;
  }
  mScanPub->publish(scan);
}

void WnavDriver::step()
{
  const double now = wb_robot_get_time();
  const double dt = now - mLastStepTime;
  mLastStepTime = now;
  publishOdometry(dt);
  if (mLidar && now - mLastScanTime >= 0.1) {
    mLastScanTime = now;
    publishScan();
  }
}
}  // namespace wnav_driver

// pluginlib finds the class through this registration. Without it the library loads, the XML is
// read, and creation fails with "Could not create class of type wnav_driver::WnavDriver" - which
// reads like a name mismatch and is a missing export.
PLUGINLIB_EXPORT_CLASS(wnav_driver::WnavDriver, webots_ros2_driver::PluginInterface)
