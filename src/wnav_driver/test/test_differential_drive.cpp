// The odometry arithmetic, tested without a simulator.
//
// A wrong sign, a radius used where the track belongs, or an integration that adds distance along
// the old heading all still produce a robot that drives and an /odom topic that publishes. These
// cases are the ones where the answer is known in closed form, so the check fails when the maths
// changes rather than when the robot does.
#include <gtest/gtest.h>

#include <cmath>

#include "wnav_driver/DifferentialDrive.hpp"

using wnav_driver::DifferentialDrive;

namespace
{
DifferentialDrive robot()
{
  DifferentialDrive d;
  d.wheel_radius = 0.033;
  d.track = 0.18;
  d.max_wheel_speed = 6.28;
  return d;
}
}  // namespace

TEST(DifferentialDrive, straightLineGivesEqualWheelSpeeds)
{
  const auto s = robot().wheelSpeeds(0.15, 0.0);
  EXPECT_NEAR(s.left, 0.15 / 0.033, 1e-12);
  EXPECT_NEAR(s.right, 0.15 / 0.033, 1e-12);
  EXPECT_DOUBLE_EQ(s.left, s.right);
}

TEST(DifferentialDrive, turningSlowsTheInsideWheel)
{
  const auto s = robot().wheelSpeeds(0.0, 1.0);
  // Pure rotation: equal and opposite, and each is (w * track / 2) / radius.
  EXPECT_NEAR(s.left, -(1.0 * 0.09) / 0.033, 1e-12);
  EXPECT_NEAR(s.right, (1.0 * 0.09) / 0.033, 1e-12);
}

TEST(DifferentialDrive, theWheelsCannotBeAskedForMoreThanTheyCanDo)
{
  const auto s = robot().wheelSpeeds(10.0, 0.0);
  EXPECT_DOUBLE_EQ(s.left, 6.28);
  EXPECT_DOUBLE_EQ(s.right, 6.28);
  const auto back = robot().wheelSpeeds(-10.0, 0.0);
  EXPECT_DOUBLE_EQ(back.left, -6.28);
  EXPECT_DOUBLE_EQ(back.right, -6.28);
}

TEST(DifferentialDrive, theFastestTheRobotCanGoIsTheWheelSpeedTimesTheRadius)
{
  const auto d = robot();
  EXPECT_NEAR(d.max_wheel_speed * d.wheel_radius, 0.20724, 1e-5);
}

TEST(DifferentialDrive, equalArcsGoStraightAlongTheHeading)
{
  const auto d = robot();
  const auto p = d.integrate({0.0, 0.0, 0.0}, 0.1, 0.1);
  EXPECT_NEAR(p.x, 0.1, 1e-12);
  EXPECT_NEAR(p.y, 0.0, 1e-12);
  EXPECT_NEAR(p.yaw, 0.0, 1e-12);
}

TEST(DifferentialDrive, oppositeArcsTurnInPlace)
{
  const auto d = robot();
  const auto p = d.integrate({0.0, 0.0, 0.0}, -0.05, 0.05);
  EXPECT_NEAR(p.x, 0.0, 1e-12);
  EXPECT_NEAR(p.y, 0.0, 1e-12);
  EXPECT_NEAR(p.yaw, 0.1 / 0.18, 1e-12);
}

TEST(DifferentialDrive, anArcIsIntegratedAtTheMidpointHeading)
{
  const auto d = robot();
  const double dl = 0.10, dr = 0.20;
  const auto p = d.integrate({0.0, 0.0, 0.0}, dl, dr);
  const double dtheta = (dr - dl) / d.track;
  const double ds = 0.5 * (dl + dr);
  EXPECT_NEAR(p.x, ds * std::cos(0.5 * dtheta), 1e-12);
  EXPECT_NEAR(p.y, ds * std::sin(0.5 * dtheta), 1e-12);
  EXPECT_NEAR(p.yaw, dtheta, 1e-12);
}

TEST(DifferentialDrive, aFullTurnComesBackToWhereItStarted)
{
  // The invariant that catches an integration which drifts: drive the two wheels in opposite
  // directions until the heading has gone through 2*pi, in 360 steps, and the pose must return.
  const auto d = robot();
  DifferentialDrive::Pose p{0.0, 0.0, 0.0};
  const double arc = 2.0 * M_PI * d.track / 2.0 / 360.0;
  for (int i = 0; i < 360; ++i) {
    p = d.integrate(p, -arc, arc);
  }
  EXPECT_NEAR(p.x, 0.0, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
  EXPECT_NEAR(std::remainder(p.yaw, 2.0 * M_PI), 0.0, 1e-9);
}

TEST(DifferentialDrive, theTrackIsTheDenominatorOfTheTurn)
{
  // A robot whose track is doubled turns half as far for the same wheel arcs. This is the case that
  // fails when the wheel radius is used where the track belongs, which is the usual typo.
  auto wide = robot();
  wide.track = 0.36;
  const auto a = robot().integrate({0.0, 0.0, 0.0}, 0.0, 0.1);
  const auto b = wide.integrate({0.0, 0.0, 0.0}, 0.0, 0.1);
  EXPECT_NEAR(a.yaw, 2.0 * b.yaw, 1e-12);
}
