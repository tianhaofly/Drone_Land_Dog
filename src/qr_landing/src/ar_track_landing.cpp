#include <ros/ros.h>
#include "LandingFSM.h"

int main(int argc, char** argv)
{
    // 1. 初始化 ROS 节点
    ros::init(argc, argv, "landing_node");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~"); // 用于读取 launch 文件中的 PD 参数

    // 2. 实例化状态机对象
    // 构造函数 LandingFSM(ros::NodeHandle& nh, ros::NodeHandle& nh_private)
    LandingFSM fsm(nh, nh_private);

    // 频率建议设为 30Hz 以上，保证控制的实时性
    ros::Rate rate(50.0);

    // 3. [安全检查] 等待飞控连接及位置初始化
    // 必须拿到本地里程计位置（init_position_z_take_off），否则起飞高度会错
    while(ros::ok())
    {
        bool connected = fsm.current_state.connected;
        bool pos_inited = fsm.flag_init_position; // 对应你代码中的位置初始化标志

        if(connected && pos_inited) break;

        // if(!connected) ROS_INFO_THROTTLE(2.0, "Waiting for FCU connection...");
        // else if(!pos_inited) ROS_INFO_THROTTLE(2.0, "Waiting for Local Position (GPS/Optic Flow)...");

        ros::spinOnce();
        rate.sleep();
    }
    
    // ROS_INFO("FCU Connected and Position Initialized. Starting Task...");

    // 4. [任务循环]
    // 这里 fsm.process() 内部已经包含了从 WAIT_CONNECT 到 END 的所有逻辑
    while(ros::ok())
    {
        fsm.process(); 
        
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}