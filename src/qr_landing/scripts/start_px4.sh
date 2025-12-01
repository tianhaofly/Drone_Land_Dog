#!/bin/bash

#将PX4和PX4_SITL放入路径
PX4_DIR=/home/tianhaofly/PX4_Autopilot
BUILD_DIR=$PX4_DIR/build/px4_sitl_default

#不输出仿真文件
export PX4_SIM_MODEL=none

# 运行 PX4 SITL
$BUILD_DIR/bin/px4 $PX4_DIR/ROMFS/px4fmu_common -s etc/init.d-posix/rcS
