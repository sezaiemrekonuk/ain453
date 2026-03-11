#!/usr/bin/env python3
import os

import rospy
from duckietown_msgs.msg import WheelsCmdStamped
from sensor_msgs.msg import Range

STOP_DISTANCE_M = 0.10    # stop 10 cm from obstacle
SLOW_DISTANCE_M = 0.30    # begin decelerating at 30 cm
CRUISE_SPEED    = 0.30    # straight-line cruising throttle (0 – 1)
MIN_SPEED       = 0.15    # lowest throttle while still creeping forward
CONTROL_HZ      = 20      # control-loop frequency


class PrecisionBraking:
    def __init__(self):
        self.vehicle = os.environ.get("VEHICLE_NAME", "duckiebot")
        rospy.init_node("precision_braking", anonymous=False)

        self._wheels_pub = rospy.Publisher(
            "/{}/wheels_driver_node/wheels_cmd".format(self.vehicle),
            WheelsCmdStamped,
            queue_size=1,
        )

        self._tof_range = float("inf")
        self._tof_ok = False
        rospy.Subscriber(
            "/{}/front_center_tof_driver_node/range".format(self.vehicle),
            Range,
            self._on_tof,
        )

        rospy.on_shutdown(self._stop)

    # callbacks

    def _on_tof(self, msg):
        self._tof_range = msg.range
        self._tof_ok = True

    # helpers

    def _send_wheels(self, left, right):
        cmd = WheelsCmdStamped()
        cmd.header.stamp = rospy.Time.now()
        cmd.vel_left = left
        cmd.vel_right = right
        self._wheels_pub.publish(cmd)

    def _stop(self):
        self._send_wheels(0.0, 0.0)

    @staticmethod
    def _approach_speed(distance):
        """Linearly ramp speed from CRUISE → MIN between SLOW and STOP."""
        if distance >= SLOW_DISTANCE_M:
            return CRUISE_SPEED
        t = (distance - STOP_DISTANCE_M) / (SLOW_DISTANCE_M - STOP_DISTANCE_M)
        t = max(0.0, min(1.0, t))
        return MIN_SPEED + t * (CRUISE_SPEED - MIN_SPEED)

    # main loop

    def run(self):
        rate = rospy.Rate(CONTROL_HZ)

        rospy.loginfo("[braking] waiting for ToF sensor data ...")
        deadline = rospy.Time.now() + rospy.Duration(10)
        while not self._tof_ok and not rospy.is_shutdown():
            if rospy.Time.now() > deadline:
                rospy.logwarn("[braking] no ToF data after 10 s — proceeding")
                break
            rate.sleep()

        rospy.loginfo(
            "[braking] mission START — target stop distance: %d cm",
            int(STOP_DISTANCE_M * 100),
        )

        while not rospy.is_shutdown():
            d = self._tof_range

            if d <= STOP_DISTANCE_M:
                self._stop()
                rospy.loginfo(
                    "[braking] OBSTACLE at %.1f cm — STOPPED", d * 100
                )
                break

            speed = self._approach_speed(d)
            self._send_wheels(speed, speed)
            rospy.loginfo("[braking] dist=%.1f cm  speed=%.2f", d * 100, speed)
            rate.sleep()

        # hold stop command briefly to guarantee wheels are off
        for _ in range(int(CONTROL_HZ * 0.5)):
            self._stop()
            rate.sleep()

        rospy.loginfo("[braking] mission COMPLETE")


if __name__ == "__main__":
    try:
        PrecisionBraking().run()
    except rospy.ROSInterruptException:
        pass
