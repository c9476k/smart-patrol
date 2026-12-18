#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Auto patrol: reads maps/waypoints.yaml and visits each waypoint through
move_base in order, then loops. Waypoints are in the map frame (collected
with waypoint_collector.py).
(Python 2.7 compatible for ROS Melodic)

Behaviour:
  - Navigate to every waypoint in file order.
  - On failure: retry up to ~retries times, then skip to the next point.
  - Stay ~stay seconds at each reached waypoint.
  - Loop the whole list by default (param ~loop).
  - Publishes /patrol/status and /patrol/current_waypoint (std_msgs/String).
"""
import os
import rospy
import yaml
import actionlib

from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String
import tf


def euler_to_quaternion(yaw):
    return tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)


class AutoPatrol(object):
    def __init__(self):
        rospy.init_node('auto_patrol', anonymous=True)

        path = rospy.get_param('~waypoints_file', '')
        if not path:
            import rospkg
            rp = rospkg.RosPack()
            path = os.path.join(rp.get_path('smart_patrol'),
                                'maps', 'waypoints.yaml')

        self.loop = rospy.get_param('~loop', True)
        self.retries = rospy.get_param('~retries', 2)
        self.goal_timeout = rospy.get_param('~goal_timeout', 60.0)
        self.start_delay = rospy.get_param('~start_delay', 5.0)

        self.waypoints = self.load_waypoints(path)
        if self.waypoints is None or len(self.waypoints) == 0:
            rospy.logerr('No waypoints loaded. Collect them first with '
                         'waypoint_collector.py (2D Nav Goal in RViz).')
            return

        self.client = actionlib.SimpleActionClient('move_base',
                                                   MoveBaseAction)
        self.status_pub = rospy.Publisher('/patrol/status', String,
                                          queue_size=10)
        self.wp_pub = rospy.Publisher('/patrol/current_waypoint', String,
                                      queue_size=10)
        rospy.on_shutdown(self.on_shutdown)

    def on_shutdown(self):
        try:
            self.client.cancel_goal()
        except Exception:
            pass
        try:
            self.status_pub.publish(String('STOPPED'))
        except Exception:
            pass

    def load_waypoints(self, path):
        if not os.path.exists(path):
            rospy.logerr('Waypoints file not found: %s', path)
            return None
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        if not data:
            return []
        wps = data.get('waypoints', [])
        rospy.loginfo('Loaded %d waypoints from %s', len(wps), path)
        return wps

    def publish_status(self, text):
        self.status_pub.publish(String(text))

    def go_to(self, wp):
        """Send one goal and wait. Returns 'ok', 'fail' or 'timeout'."""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = wp['x']
        goal.target_pose.pose.position.y = wp['y']
        goal.target_pose.pose.position.z = 0.0
        q = euler_to_quaternion(wp.get('yaw', 0.0))
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        self.client.send_goal(goal)
        finished = self.client.wait_for_result(
            rospy.Duration(self.goal_timeout))
        if not finished:
            self.client.cancel_goal()
            return 'timeout'

        state = self.client.get_state()
        if state == GoalStatus.SUCCEEDED:
            return 'ok'
        return 'fail'

    def run(self):
        if self.waypoints is None or len(self.waypoints) == 0:
            return
        rospy.loginfo('Waiting for move_base action server...')
        if not self.client.wait_for_server(rospy.Duration(15.0)):
            rospy.logerr('move_base server not available')
            return

        rospy.loginfo('move_base connected. Patrol starts in %.0f s',
                      self.start_delay)
        rospy.sleep(self.start_delay)

        lap = 0
        while not rospy.is_shutdown():
            lap += 1
            rospy.loginfo('==== Lap %d: %d waypoints ====',
                          lap, len(self.waypoints))
            for i, wp in enumerate(self.waypoints):
                if rospy.is_shutdown():
                    break
                name = wp.get('name', 'wp%d' % (i + 1))
                rospy.loginfo('-> Waypoint %d/%d: %s (%.2f, %.2f)',
                              i + 1, len(self.waypoints), name,
                              wp['x'], wp['y'])
                self.wp_pub.publish(String(name))
                self.publish_status('NAVIGATING')

                result = 'fail'
                for attempt in range(self.retries + 1):
                    result = self.go_to(wp)
                    if result == 'ok':
                        break
                    rospy.logwarn('Attempt %d/%d failed (%s)',
                                  attempt + 1, self.retries + 1, result)
                    rospy.sleep(1.0)

                if result == 'ok':
                    self.publish_status('ARRIVED')
                    stay = float(wp.get('stay', 2.0))
                    rospy.loginfo('Arrived at %s, stay %.1f s', name, stay)
                    rospy.sleep(stay)
                else:
                    self.publish_status('SKIPPED')
                    rospy.logwarn('Skip waypoint %s after %d attempts',
                                  name, self.retries + 1)

            if not self.loop:
                break
            rospy.loginfo('Lap %d done. Next lap...', lap)
            rospy.sleep(3.0)

        self.publish_status('FINISHED')
        rospy.loginfo('Patrol finished.')


if __name__ == '__main__':
    AutoPatrol().run()