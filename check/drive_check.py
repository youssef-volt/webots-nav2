#!/usr/bin/env python3
"""Prove that the simulation is running and that the robot answers a velocity command.

This is the check the CI job runs. It is deliberately not a set of `ros2 topic echo` calls with
`|| true` after them: a topic that never appears has to fail the run, and the number that decides
the outcome is the distance the odometry reports, not the presence of a topic name.

    python3 check/drive_check.py [--timeout 240] [--speed 0.15] [--seconds 3.0] [--min-distance 0.20]

Exit code 0 only when every one of these holds:
  * /odom is published, and its header says frame odom with a child frame of base_link
  * /scan is published with 360 ranges, at least a quarter of them finite, and the finite ones are
    inside the range limits the message itself declares
  * a /cmd_vel of +x for `seconds` moves the odometry at least `min-distance` metres forward
  * the robot's yaw stays within 0.15 rad while driving straight

Every number it measured is printed on one line prefixed `RESULT`.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe:
    def __init__(self, node):
        self.node = node
        self.odom = []
        self.scan = None
        # /clock is the simulator saying it is stepping. Without it nothing downstream can move,
        # and "no /odom" and "no simulation" look the same from the outside.
        self.clock_count = 0
        self.clock_last = None
        self.cmd = node.create_publisher(TwistStamped, "/cmd_vel", rclpy.qos.QoSProfile(depth=1))
        node.create_subscription(Odometry, "/odom", self._odom, 10)
        node.create_subscription(LaserScan, "/scan", self._scan, 10)
        node.create_subscription(Clock, "/clock", self._clock, qos_profile_sensor_data)

    def _odom(self, msg):
        self.odom.append(msg)

    def _scan(self, msg):
        self.scan = msg

    def _clock(self, msg):
        self.clock_count += 1
        self.clock_last = msg.clock.sec + msg.clock.nanosec * 1e-9

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)


def fail(reason):
    print("FAIL: " + reason)
    return 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=420.0, help="seconds to wait for the topics")
    ap.add_argument("--speed", type=float, default=0.15, help="m/s commanded forward")
    ap.add_argument("--seconds", type=float, default=3.0, help="how long to drive at most, in "
                    "simulation time once the odometry is moving")
    ap.add_argument("--min-distance", type=float, default=0.20, help="metres the odometry must show")
    ap.add_argument("--max-seconds", type=float, default=40.0,
                    help="wall-clock ceiling for the drive, because a software-rendered simulation "
                         "on two cores runs slower than real time")
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("drive_check")
    probe = Probe(node)

    # 1. The topics. The simulator takes most of a minute to come up under xvfb, so this waits.
    # Webots under xvfb takes between seventy seconds and four minutes to reach the controller,
    # depending on how loaded the machine is, and the controller itself retries for fifty seconds
    # while the world is still loading. So this waits, and says what it is waiting for while it does.
    deadline = time.monotonic() + args.timeout
    last_report = 0.0
    while time.monotonic() < deadline and (not probe.odom or probe.scan is None):
        rclpy.spin_once(node, timeout_sec=0.2)
        waited = args.timeout - (deadline - time.monotonic())
        if waited - last_report >= 30.0:
            last_report = waited
            print("waiting %.0f s: odom messages %d, scan %s, /clock %d (sim time %s)"
                  % (waited, len(probe.odom), "yes" if probe.scan is not None else "no",
                     probe.clock_count, probe.clock_last), flush=True)
    if not probe.odom:
        if probe.clock_count == 0:
            return fail("/odom published nothing within %.0f s, and /clock published nothing "
                        "either: the simulation is not stepping, so no plugin is being stepped"
                        % args.timeout)
        return fail("/odom published nothing within %.0f s while /clock advanced %d times to %s: "
                    "the simulation is running and the driver is not publishing"
                    % (args.timeout, probe.clock_count, probe.clock_last))
    if probe.scan is None:
        return fail("/scan published nothing within %.0f s" % args.timeout)

    scan = probe.scan
    ranges = list(scan.ranges)
    finite = [r for r in ranges if math.isfinite(r)]
    if len(ranges) != 360:
        return fail("/scan carries %d ranges, the world asks for 360" % len(ranges))
    if len(finite) < len(ranges) // 4:
        return fail("/scan has only %d finite ranges of %d: the lidar is not seeing the arena"
                    % (len(finite), len(ranges)))
    if min(finite) < scan.range_min or max(finite) > scan.range_max:
        return fail("/scan has a range outside its own declared limits [%g, %g]: %g..%g"
                    % (scan.range_min, scan.range_max, min(finite), max(finite)))

    # The robot must be still before anything is commanded. A motor told to reach an infinite
    # position with a non-zero velocity target drives at that velocity from the moment the driver
    # starts, and a check that only measures the commanded motion cannot see it: the robot would
    # have passed this test while creeping forward the whole time.
    rest_start = len(probe.odom)
    probe.spin_for(1.5)
    rest = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in probe.odom[rest_start:]]
    rest_path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(rest, rest[1:]))
    if rest_path > 0.01:
        return fail("the robot moved %.4f m in 1.5 s with no command: something is driving it"
                    % rest_path)

    first = probe.odom[-1]
    if first.header.frame_id != "odom" or first.child_frame_id != "base_link":
        return fail("/odom header is '%s' -> '%s', expected 'odom' -> 'base_link'"
                    % (first.header.frame_id, first.child_frame_id))

    # 2. The command. A TwistStamped at 10 Hz until the odometry shows the distance, or until the
    #    wall-clock ceiling. The sim time in which it happened is what gets reported: on a loaded
    #    runner a second of wall clock is not a second of simulation.
    cmd = TwistStamped()
    cmd.header.frame_id = "base_link"
    cmd.twist.linear.x = args.speed
    start = time.monotonic()
    first_odom_at_command = len(probe.odom)
    travelled = 0.0
    while time.monotonic() - start < args.max_seconds:
        cmd.header.stamp = node.get_clock().now().to_msg()
        probe.cmd.publish(cmd)
        probe.spin_for(0.1)
        poses = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in probe.odom]
        travelled = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:]))
        if travelled >= args.min_distance:
            break
    stop = TwistStamped()
    stop.header.frame_id = "base_link"
    stop.header.stamp = node.get_clock().now().to_msg()
    for _ in range(10):
        probe.cmd.publish(stop)
        probe.spin_for(0.05)
    probe.spin_for(0.5)

    # 3. What the odometry says. The path length, not the straight-line distance, so a robot that
    #    wanders still has to show the motion.
    poses = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in probe.odom]
    path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:]))
    dx = poses[-1][0] - poses[0][0]
    yaw = 2.0 * math.atan2(probe.odom[-1].pose.pose.orientation.z,
                           probe.odom[-1].pose.pose.orientation.w)
    if path < args.min_distance:
        return fail("drove %.4f m of path (x advanced %.4f m) for a %.2f m/s command held for %.1f s "
                    "of wall clock; %.2f m was required. The odometry is alive, so either the "
                    "wheels are not turning or the command is not reaching the driver"
                    % (path, dx, args.speed, time.monotonic() - start, args.min_distance))
    if abs(yaw) > 0.15:
        return fail("yaw drifted to %.4f rad while driving straight" % yaw)

    def stamp_of(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    start_msg = probe.odom[min(first_odom_at_command, len(probe.odom) - 1)]
    sim_seconds = stamp_of(probe.odom[-1]) - stamp_of(start_msg)
    print("RESULT rest_path_m=%.4f odom_messages=%d scan_ranges=%d scan_finite=%d scan_min=%.3f scan_max=%.3f "
          "path_m=%.4f x_m=%.4f yaw_rad=%.4f commanded=%.3f m/s for %.2f s of simulation time "
          "(%.1f s of wall clock) in %d odometry messages"
          % (rest_path, len(probe.odom), len(ranges), len(finite), min(finite), max(finite),
             path, dx, yaw, args.speed, sim_seconds, time.monotonic() - start, len(probe.odom)))
    print("PASS")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
