cmake_minimum_required(VERSION 3.0.2)
project(mission_five)

find_package(catkin REQUIRED COMPONENTS
  roscpp rospy std_msgs std_srvs geometry_msgs
  sensor_msgs nav_msgs mavros_msgs cv_bridge
  pcl_ros pcl_conversions tf2 tf2_ros tf2_geometry_msgs
)

find_package(PCL REQUIRED QUIET)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs std_srvs geometry_msgs
                 sensor_msgs nav_msgs mavros_msgs cv_bridge
                 pcl_ros pcl_conversions tf2 tf2_ros tf2_geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include
  ${PCL_INCLUDE_DIRS}
)
link_directories(${PCL_LIBRARY_DIRS})

###########
## Build ##
###########

# 避障算法核心（与最终版 avoidance.h 一一对应，TODO 处就是优化插槽）
add_library(avoidance_core src/avoidance_core.cpp)
target_link_libraries(avoidance_core ${catkin_LIBRARIES} ${PCL_LIBRARIES})

# 避障节点：只读传感器 + 发速度，不碰飞控模式
add_executable(avoidance_node src/avoidance_node.cpp)
target_link_libraries(avoidance_node avoidance_core ${catkin_LIBRARIES} ${PCL_LIBRARIES})

# 点云/激光感知节点：输出柱子 PoseArray
add_executable(pillar_perception src/pillar_perception.cpp)
target_link_libraries(pillar_perception ${catkin_LIBRARIES} ${PCL_LIBRARIES})

#############
## Install ##
#############

catkin_install_python(PROGRAMS
  scripts/mission_control.py
  scripts/mission_demo.py
  scripts/vision_mission.py
  scripts/avoid_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
