#!/bin/bash

#路径配置
#1、无人机代码路径空间
ROS_WS = ~/Drone_ws_ROS1
#2、rl_sar路径空间
RL_SAR_DIR = ~/rl_sar
#3、PX4路径
PX4_DIR = ~/PX4_Autopilot

#定义启动函数，用于启动阻塞式窗口
#gnome-terminal --window:打开一个新的ubuntu默认终端窗口
#--title="$1"：设置新窗口的标题。$1代表第一个传过来的参数
#--bash -c:在新窗口启动bash并执行双引号的指令
#source $ROS_WS/devel/setup.bash:自动加载ROS工作空间的变量
#$2:执行第二个变量
#exec bash：执行后启动日志
run_cmd(){
    gnome-terminal --window --title="$1" --bash -c "source $ROS_WS/devel/setup.bash; $2; exec bash"
}

echo"正在启动无人机和机械狗"

#1、启动仿真环境GO2W
run_cmd""