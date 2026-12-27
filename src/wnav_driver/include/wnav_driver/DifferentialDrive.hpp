#ifndef WNAV_DRIVER_DIFFERENTIALDRIVE_HPP
#define WNAV_DRIVER_DIFFERENTIALDRIVE_HPP

#include <cmath>

namespace wnav_driver
{
//: The two pieces of arithmetic a differential drive is: a body twist to wheel speeds, and wheel
//: arcs back to a pose. Kept out of the plugin so it can be tested without a simulator - the plugin
//: needs Webots, the maths needs nothing, and the maths is what a wrong odometry comes from.
struct DifferentialDrive
{
  double wheel_radius = 0.033;   // m
  double track = 0.18;           // m, centre to centre of the two wheels
  double max_wheel_speed = 6.28; // rad/s, what the motor can do

  struct WheelSpeeds
  {
    double left;
    double right;
  };

  struct Pose
  {
    double x;
    double y;
    double yaw;
  };

  static double clampTo(double v, double lim)
  {
    return v > lim ? lim : (v < -lim ? -lim : v);
  }

  //: The wheel speeds that give this body twist, clamped to what the motors can do. The clamp is
  //: the point: a command the robot cannot follow is not silently scaled into something that looks
  //: like it was followed.
  WheelSpeeds wheelSpeeds(double v, double w) const
  {
    WheelSpeeds s;
    s.left = clampTo((v - w * track / 2.0) / wheel_radius, max_wheel_speed);
    s.right = clampTo((v + w * track / 2.0) / wheel_radius, max_wheel_speed);
    return s;
  }

  //: Midpoint integration of the two wheel arcs. Exact for a circular arc, which is why this is not
  //: the average distance added along the heading the robot had at the start of the step.
  Pose integrate(const Pose & p, double dl, double dr) const
  {
    const double ds = 0.5 * (dl + dr);
    const double dtheta = (dr - dl) / track;
    Pose q;
    q.x = p.x + ds * std::cos(p.yaw + 0.5 * dtheta);
    q.y = p.y + ds * std::sin(p.yaw + 0.5 * dtheta);
    q.yaw = p.yaw + dtheta;
    return q;
  }
};
}  // namespace wnav_driver

#endif
