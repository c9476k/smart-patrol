#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Keyboard teleop node for patrol robot (WASD control)
Controls:
  W - move forward
  S - move backward
  A - turn left
  D - turn right
  Space - stop and hold (pause)
  Q - quit

Behavior:
  - While a movement key is held, velocity is continuously published
    at 20Hz, overriding move_base.
  - When the key is released, velocity smoothly decays to zero.
  - When no key is pressed and velocity is zero, nothing is published,
    so move_base (autonomous navigation) can take over.
  - Space holds the robot stopped.

Publishes geometry_msgs/Twist to /cmd_vel topic.
Compatible with Python 2.7 (ROS Melodic).
"""

import rospy
from geometry_msgs.msg import Twist
import sys
import select
import termios
import tty


def getKey(timeout=0.05):
    """Non-blocking key read with timeout (seconds)."""
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    global settings

    settings = termios.tcgetattr(sys.stdin)

    rospy.init_node('keyboard_teleop', anonymous=True)

    linear_speed = rospy.get_param('~linear_speed', 0.3)    # m/s
    angular_speed = rospy.get_param('~angular_speed', 1.0)   # rad/s
    linear_decel = rospy.get_param('~linear_decel', 2.0)     # m/s^2
    angular_decel = rospy.get_param('~angular_decel', 4.0)   # rad/s^2

    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(20)

    twist = Twist()
    current_linear = 0.0
    current_angular = 0.0
    paused = False

    print("========================================")
    print("  Patrol Robot Keyboard Teleop")
    print("========================================")
    print("  W - forward")
    print("  S - backward")
    print("  A - turn left")
    print("  D - turn right")
    print("  Space - stop and hold")
    print("  Q - quit")
    print("  Hold key to move, release to stop")
    print("  No key -> move_base takes over")
    print("========================================")

    try:
        while not rospy.is_shutdown():
            key = getKey(timeout=0.05)
            key_pressed = True

            if key == 'w' or key == 'W':
                current_linear = linear_speed
                current_angular = 0.0
                paused = False
            elif key == 's' or key == 'S':
                current_linear = -linear_speed
                current_angular = 0.0
                paused = False
            elif key == 'a' or key == 'A':
                current_linear = 0.0
                current_angular = angular_speed
                paused = False
            elif key == 'd' or key == 'D':
                current_linear = 0.0
                current_angular = -angular_speed
                paused = False
            elif key == ' ':
                current_linear = 0.0
                current_angular = 0.0
                paused = True
            elif key == 'q' or key == 'Q':
                print("\nQuitting teleop...")
                break
            else:
                key_pressed = False
                if not paused:
                    # smooth deceleration
                    dt = 0.05
                    if current_linear > 0:
                        current_linear = max(0.0, current_linear - linear_decel * dt)
                    elif current_linear < 0:
                        current_linear = min(0.0, current_linear + linear_decel * dt)

                    if current_angular > 0:
                        current_angular = max(0.0, current_angular - angular_decel * dt)
                    elif current_angular < 0:
                        current_angular = min(0.0, current_angular + angular_decel * dt)

            # Publish continuously when there is velocity (key held or decaying)
            # or when paused (holding stop)
            if key_pressed or paused or abs(current_linear) > 0.001 or abs(current_angular) > 0.001:
                twist.linear.x = current_linear
                twist.angular.z = current_angular
                pub.publish(twist)

            rate.sleep()

    except rospy.ROSInterruptException:
        pass
    finally:
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        pub.publish(twist)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("\nTeleop stopped. Robot halted.")


if __name__ == '__main__':
    main()
