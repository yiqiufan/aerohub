cmake_minimum_required(VERSION 3.0.2)
project(airhunt_exec_adapter)

find_package(catkin REQUIRED COMPONENTS rospy nav_msgs quadrotor_msgs)

catkin_package(CATKIN_DEPENDS rospy nav_msgs quadrotor_msgs)

catkin_install_python(PROGRAMS scripts/pos_cmd_relay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
