#!/usr/bin/env python3
"""Publishes /clock slower than real time (steps of 1 ms, never skipping one) and logs wall and ROS time.

ROS time starts near zero: the quadrotor simulator reads the time before the first /clock message, gets zero, and
would otherwise publish its odometry at every step instead of at 200 Hz.
"""
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock

STEP = 0.001  # s of ROS time, one step of the quadrotor simulator


def main():
    speed, log_path = float(sys.argv[1]), sys.argv[2]
    rospy.init_node("slow_clock", disable_rostime=True)
    pub = rospy.Publisher("/clock", Clock, queue_size=100)
    due = time.monotonic()
    count = 1
    with open(log_path, "w", encoding="ascii") as log:
        while not rospy.is_shutdown():
            now = rospy.Time.from_sec(count * STEP)
            pub.publish(Clock(clock=now))
            if count % 100 == 0:
                log.write("%.4f %.4f\n" % (time.time(), now.to_sec()))
                log.flush()
            count += 1
            due = max(due + STEP / speed, time.monotonic() - 0.01)
            time.sleep(max(0.0, due - time.monotonic()))


if __name__ == "__main__":
    main()
