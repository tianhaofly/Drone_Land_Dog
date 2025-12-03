cmake_minimum_required(VERSION 3.0.2)
project(qr_landing)

## Compile as C++11 (optional)
## 加入编译C++
add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  cv_bridge                 #Opencv与ROS桥接，用于图像处理
  geometry_msgs             #几何消息类型（点、姿态等）
  image_transport           #图像传输，压缩和传输图像
  rospy                     #ROS Python客户端库
  sensor_msgs               #传感器消息（图像、激光扫描等）
  std_msgs                  #标准消息类型（字符串，整数等）
  roscpp                    #C++ROS节点
)

###################################
## catkin specific configuration ##
###################################
#catkin包配置，声明包的依赖关系
catkin_package(
  CATKIN_DEPENDS cv_bridge geometry_msgs image_transport rospy sensor_msgs std_msgs roscpp
)

###########
## Build ##
###########

## Include directories (如果有头文件)
include_directories(
  ${catkin_INCLUDE_DIRS}
)

#这里添加C++节点
#Offboard
add_executable(offboard_single_position src/offboard_single_position.cpp)
target_link_libraries(offboard_single_position ${catkin_LIBRARIES})

#############
## Install ##
#############

#安装无人机模型资源
install(DIRECTORY worlds/p230/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/worlds/p230
)

#安装Unitree_GO2_Wheel资源
install(DIRECTORY worlds/unitree/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/worlds/unitree
)

#############################################
#######Install Application Layer File########
#############################################

# 安装 launch 文件
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# 如果有 Python 脚本
install(PROGRAMS
  scripts/*.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

#安装start_px4.sh脚本
install(PROGRAMS
   scripts/start_px4.sh
   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

#if use src and config package, note off following codes
# install(DIRECTORY config
#   DESTINATION $(CATKIN_PACKAGE_SHARE_DESTINATION)/config
# ) 

# install(DIRECTORY src
#   DESTINATION $(CATKIN_PACKAGE_SHARE_DESTINATION)/src
# )
