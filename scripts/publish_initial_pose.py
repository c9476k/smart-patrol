#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Publish the initial pose ONCE so that the SLAM map frame is aligned with
the Gazebo world frame: map coordinates = world coordinates.

Why this node exists:
  The gazebo_ros_diff_drive odometry always starts at (0,0,0). If gmapping
  builds the map without an initial pose, the map origin lands on the spawn
  point and every saved waypoint / AMCL pose gets shifted by the spawn
  offset. Publishing (spawn_x, spawn_y, spawn_yaw) to /initialpose anchors
  the map origin to the world origin -> RViz, map and Gazebo all agree.
"""
import rospy
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    rospy.init_node('publish_initial_pose', anonymous=True)

    x = rospy.get_param('~x', 1.711)
    y = rospy.get_param('~y', 1.758)
    yaw = rospy.get_param('~yaw', 3.14159)
    delay = rospy.get_param('~delay', 5.0)
    frame = rospy.get_param('~frame_id', 'map')

    pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped,
                          queue_size=1, latch=True)

    # Wait for gmapping/amcl to come up and for the robot to settle
    rospy.sleep(delay)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = frame
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = 0.0
    q = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
    msg.pose.pose.orientation.x = q[0]
    msg.pose.pose.orientation.y = q[1]
    msg.pose.pose.orientation.z = q[2]
    msg.pose.pose.orientation.w = q[3]
    # Initial uncertainty (matches amcl_params.yaml)
    msg.pose.covariance[0] = 0.1
    msg.pose.covariance[7] = 0.1
    msg.pose.covariance[35] = 0.15

    pub.publish(msg)
    rospy.loginfo('Initial pose published: (%.3f, %.3f, %.3f rad)',
                  x, y, yaw)


if __name__ == '__main__':
    main()