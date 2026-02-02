cmake_minimum_required(VERSION 3.0.2)
project(qr_landing)

## Compile as C++11 (optional)
## 加入编译C++
add_compile_options(-std=c++11)

# (A) 查找 yaml-cpp
find_package(yaml-cpp REQUIRED)

# (B) 查找 OpenCV
find_package(OpenCV REQUIRED)

#(C) 查找Eigen3
find_package(Eigen3 REQUIRED)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  cv_bridge                 #Opencv与ROS桥接，用于图像处理
  geometry_msgs             #几何消息类型（点、姿态等）
  image_transport           #图像传输，压缩和传输图像
  rospy                     #ROS Python客户端库
  sensor_msgs               #传感器消息（图像、激光扫描等）
  std_msgs                  #标准消息类型（字符串，整数等）
  roscpp                    #C++ROS节点
  mavros_msgs
  nav_msgs
  tf
  aruco_msgs
)

###################################
## catkin specific configuration ##
###################################
#catkin包配置，声明包的依赖关系
catkin_package(
  CATKIN_DEPENDS cv_bridge geometry_msgs image_transport rospy sensor_msgs std_msgs roscpp mavros_msgs nav_msgs tf aruco_msgs
  DEPENDS OpenCV yaml-cpp Eigen3
)

#指定头文件目录
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${yaml-cpp_INCLUDE_DIRS} 
  ${EIGEN3_INCLUDE_DIRS}
)

###########
## Build ##
###########
#这里添加C++节点
# 1. Offboard - 单点位置控制节点（原有节点）
add_executable(offboard_single_position 
               src/offboard_single_position.cpp)
add_dependencies(offboard_single_position ${catkin_EXPORTED_TARGETS})
target_link_libraries(offboard_single_position
  ${catkin_LIBRARIES}
)

# 2. ArUco跟踪降落节点 - 基于二维码的降落控制
add_executable(ar_track_landing 
               src/ar_track_landing.cpp 
               src/LandingFSM.cpp)
add_dependencies(ar_track_landing ${catkin_EXPORTED_TARGETS})
target_link_libraries(ar_track_landing ${catkin_LIBRARIES})

# 3. ArUco检测节点 - 摄像头二维码检测和位姿估计
# 查找OpenCV库（用于aruco_det_node）
add_executable(aruco_det_node 
               src/aruco_det.cpp
               src/Tools.cpp)
add_dependencies(aruco_det_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(aruco_det_node
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}  # 链接 yaml-cpp
  ${OpenCV_LIBRARIES}    # 链接 OpenCV

)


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
#安装config文件夹
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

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