cmake_minimum_required(VERSION 3.0.2)
project(gesture_control)
catkin_python_setup()

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  message_generation
  seed_robotics
)

## Service files
add_service_files(
  DIRECTORY srv
  FILES ExecuteGesture.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs std_srvs message_runtime seed_robotics
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Mark Python scripts for installation
catkin_install_python(PROGRAMS
  control/gesture_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

