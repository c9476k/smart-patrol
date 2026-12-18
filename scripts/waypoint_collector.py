#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Waypoint collector: clicks in RViz -> maps/waypoints.yaml
(Python 2.7 compatible for ROS Melodic)

How to use:
  1. roslaunch smart_patrol localization.launch   (move_base must run)
  2. rosrun smart_patrol waypoint_collector.py
  3. In RViz use the "2D Nav Goal" tool and click a waypoint:
     - move_base drives the robot there at the same time, watching the
       robot lets you VERIFY the point (anti-offset check).
     - each click is recorded automatically with position + heading.
  4. Press Ctrl+C in the collector terminal to finish.

Anti-offset checks BEFORE clicking:
  - LaserScan (white points) must overlap the map walls exactly.
  - Green particle cloud must hug the robot (AMCL converged).
  - The robot must have reached the previous point before the next click.
"""
import os
import rospy
import yaml
import tf

from geometry_msgs.msg import PoseStamped


class WaypointCollector(object):
    def __init__(self):
        rospy.init_node('waypoint_collector')
        path = rospy.get_param('~output_file', '')
        if not path:
            import rospkg
            rp = rospkg.RosPack()
            path = os.path.join(rp.get_path('smart_patrol'),
                                'maps', 'waypoints.yaml')
        self.path = path
        self.waypoints = []
        self.sub = rospy.Subscriber('/move_base_simple/goal',
                                    PoseStamped, self.goal_cb)

    def goal_cb(self, msg):
        """A click of RViz 2D Nav Goal is one waypoint (map frame)."""
        q = msg.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w])
        wp = {
            'name': 'wp%d' % (len(self.waypoints) + 1),
            'x': round(msg.pose.position.x, 3),
            'y': round(msg.pose.position.y, 3),
            'yaw': round(yaw, 3),
            'stay': 2.0,
        }
        self.waypoints.append(wp)
        self.save()
        print('Waypoint %d recorded: x=%.3f y=%.3f yaw=%.3f (%.1f deg)'
              % (len(self.waypoints), wp['x'], wp['y'], wp['yaw'],
                 wp['yaw'] * 180.0 / 3.14159265))

    def save(self):
        data = {'waypoints': self.waypoints}
        with open(self.path, 'w') as f:
            yaml.safe_dump(data, f, default_flow_style=False)
        print('Saved %d waypoints to %s'
              % (len(self.waypoints), self.path))

    def run(self):
        print('Waypoint collector ready.')
        print('Use RViz "2D Nav Goal" tool to add waypoints.')
        print('Press Ctrl+C to save and exit.')
        try:
            rospy.spin()
        except KeyboardInterrupt:
            pass
        self.save()
        print('Collection finished, total %d waypoints'
              % len(self.waypoints))


if __name__ == '__main__':
    WaypointCollector().run()