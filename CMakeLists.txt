cmake_minimum_required(VERSION 2.8.3)
project(smart_patrol)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  actionlib
  actionlib_msgs
  move_base_msgs
)

## catkin specific configuration
catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs actionlib actionlib_msgs move_base_msgs
)

###########
## Build ##
###########

## Install Python scripts (available as rosrun smart_patrol <name>.py)
catkin_install_python(PROGRAMS
  scripts/auto_patrol.py
  scripts/keyboard_teleop.py
  scripts/publish_initial_pose.py
  scripts/waypoint_collector.py
  scripts/yolo_unified_detector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install launch and config files
install(DIRECTORY launch config maps worlds urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(DIRECTORY yolo/weights
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/yolo
)