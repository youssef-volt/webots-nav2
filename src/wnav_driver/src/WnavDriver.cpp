#include "wnav_driver/WnavDriver.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <webots/device.h>
#include <webots/robot.h>

#include <cmath>

namespace wnav_driver
{
namespace
{
//: A Webots time in seconds as a ROS time. The simulator's clock starts at zero, so these stamps
//: are small; every node with use_sim_time reads the same numbers from /clock.
rclcpp::Time toRosTime(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(seconds * 1e9)));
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
  mDrive.wheel_radius = number("wheel_radius", mDrive.wheel_radius);
  mDrive.track = number("track", mDrive.track);
  mDrive.max_wheel_speed = number("max_wheel_speed", mDrive.max_wheel_speed);
  mLidarZ = number("lidar_z", mLidarZ);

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

  // A Webots motor is in position control until its position is set to INFINITY. In position
  // control the target stays at zero, so wb_motor_set_velocity() is accepted, stored, and has no
  // effect at all: the wheels hold still and the odometry reports a robot that never moved.
  // The velocity has to be set to zero in the same breath: a motor told to reach an infinite
  // position with a non-zero target velocity drives at that velocity for as long as it runs, and
  // the robot creeps away from the moment the driver starts, before anyone has commanded anything.
  if (mLeftMotor) {
    wb_motor_set_position(mLeftMotor, INFINITY);
    wb_motor_set_velocity(mLeftMotor, 0.0);
  }
  if (mRightMotor) {
    wb_motor_set_position(mRightMotor, INFINITY);
    wb_motor_set_velocity(mRightMotor, 0.0);
  }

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

  mCmdVelSub = mNode->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", rclcpp::QoS(1).reliable(),
    std::bind(&WnavDriver::onCmdVel, this, std::placeholders::_1));
  mOdomPub = mNode->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
  mScanPub = mNode->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::QoS(1));
  mClockPub = mNode->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  mTfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*mNode);
  mStaticTf = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*mNode);
  {
    geometry_msgs::msg::TransformStamped fixed;
    fixed.header.stamp = toRosTime(wb_robot_get_time());
    fixed.header.frame_id = mBaseFrame;
    fixed.child_frame_id = "lidar_link";
    fixed.transform.translation.z = mLidarZ;
    fixed.transform.rotation.w = 1.0;
    mStaticTf->sendTransform(fixed);
    RCLCPP_INFO(mNode->get_logger(), "static %s -> lidar_link at z %.3f m",
                mBaseFrame.c_str(), mLidarZ);
  }

  mLastStepTime = wb_robot_get_time();
  // WB_MODE_SIMULATION, WB_MODE_PAUSE, WB_MODE_REAL_TIME, WB_MODE_RUN, WB_MODE_FAST: a paused
  // simulation blocks wb_robot_step() forever, and then no plugin is ever stepped.
  RCLCPP_INFO(mNode->get_logger(), "robot mode %d, basic time step %.1f ms",
              wb_robot_get_mode(), wb_robot_get_basic_time_step());
  RCLCPP_INFO(mNode->get_logger(),
              "drive up: wheel_radius %.4f m, track %.4f m, wheel speed ceiling %.3f rad/s "
              "(%.4f m/s)", mDrive.wheel_radius, mDrive.track, mDrive.max_wheel_speed,
              mDrive.wheel_radius * mDrive.max_wheel_speed);
}

void WnavDriver::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // geometry_msgs/Twist, not TwistStamped: that is what Nav2 publishes on /cmd_vel in this
  // distribution, and a subscription of the other type on the same topic is a subscription that
  // hears nothing at all while every node reports itself healthy. Measured, not assumed: /cmd_vel
  // answered a Twist request with linear.x -0.0068 and never answered a TwistStamped one.
  //
  // Differential kinematics: the two wheel speeds that give this body twist, clamped to what the
  // motors can do. The clamp is the point - a command the robot cannot follow is not silently
  // scaled into something that looks like it was followed.
  // The command a navigation stack sends and the command the wheels receive are two different
  // facts. "Failed to make progress" from a controller looks identical whether the robot cannot
  // move or the command never arrived, so every command is counted and the first few are printed.
  ++mCmdCount;
  if (mCmdCount <= 3 || mCmdCount % 200 == 0) {
    RCLCPP_INFO(mNode->get_logger(), "cmd_vel %ld: v %.3f m/s, w %.3f rad/s",
                mCmdCount, msg->twist.linear.x, msg->twist.angular.z);
  }
  const auto wheels = mDrive.wheelSpeeds(msg->twist.linear.x, msg->twist.angular.z);
  mLeftCmd = wheels.left;
  mRightCmd = wheels.right;
  if (mLeftMotor) wb_motor_set_velocity(mLeftMotor, mLeftCmd);
  if (mRightMotor) wb_motor_set_velocity(mRightMotor, mRightCmd);
}

void WnavDriver::publishOdometry(double dt)
{
  if (!mLeftSensor || !mRightSensor) {
    if (mSkipReasons++ < 3) RCLCPP_ERROR(mNode->get_logger(), "odom: no position sensors");
    return;
  }
  const double left = wb_position_sensor_get_value(mLeftSensor);
  const double right = wb_position_sensor_get_value(mRightSensor);
  if (!std::isfinite(left) || !std::isfinite(right)) {   // not enabled yet
    if (mSkipReasons++ < 3) {
      RCLCPP_WARN(mNode->get_logger(), "odom: sensor not ready, left %f right %f", left, right);
    }
    return;
  }
  if (!mHaveLast) {
    mLeftLast = left;
    mRightLast = right;
    mHaveLast = true;
    return;
  }
  const double dl = (left - mLeftLast) * mDrive.wheel_radius;
  const double dr = (right - mRightLast) * mDrive.wheel_radius;
  mLeftLast = left;
  mRightLast = right;

  mPose = mDrive.integrate(mPose, dl, dr);

  const auto stamp = toRosTime(wb_robot_get_time());
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = mOdomFrame;
  odom.child_frame_id = mBaseFrame;
  odom.pose.pose.position.x = mPose.x;
  odom.pose.pose.position.y = mPose.y;
  odom.pose.pose.orientation.z = std::sin(mPose.yaw / 2.0);
  odom.pose.pose.orientation.w = std::cos(mPose.yaw / 2.0);
  // The body twist this loop actually commanded, not the one it was asked for.
  odom.twist.twist.linear.x = 0.5 * (mLeftCmd + mRightCmd) * mDrive.wheel_radius;
  odom.twist.twist.angular.z =
    (mRightCmd - mLeftCmd) * mDrive.wheel_radius / mDrive.track;
  mOdomPub->publish(odom);

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = mOdomFrame;
  tf.child_frame_id = mBaseFrame;
  tf.transform.translation.x = mPose.x;
  tf.transform.translation.y = mPose.y;
  tf.transform.rotation.z = std::sin(mPose.yaw / 2.0);
  tf.transform.rotation.w = std::cos(mPose.yaw / 2.0);
  mTfBroadcaster->sendTransform(tf);
  ++mOdomCount;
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
  scan.header.stamp = toRosTime(t);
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
  ++mScanCount;
}

void WnavDriver::step()
{
  ++mStepCount;
  const double now = wb_robot_get_time();
  if (mStepCount == 1) {
    RCLCPP_INFO(mNode->get_logger(), "first step, simulation time %.3f s", now);
  } else if (mStepCount % 300 == 0) {
    RCLCPP_INFO(mNode->get_logger(),
                "step %ld at %.2f s, mode %d: odom %ld, scan %ld, cmds %ld, skips %d",
                mStepCount, now, wb_robot_get_mode(), mOdomCount, mScanCount, mCmdCount,
                mSkipReasons);
  }
  const double dt = now - mLastStepTime;
  mLastStepTime = now;
  rosgraph_msgs::msg::Clock clock;
  clock.clock = toRosTime(now);
  mClockPub->publish(clock);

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
