//包含ROS和MAVROS相关头文件 
#include <string> 
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <actionlib/client/simple_action_client.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <cmath>
#include <tf/transform_listener.h>
#include <nav_msgs/Odometry.h>
#include <mavros_msgs/CommandLong.h>   
#include <string>
#include <geometry_msgs/Twist.h>

//室外宏定义飞行高度2米，室内可适当降低高度
#define ALTITUDE  5

mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr& msg);

//定义变量，用于接收无人机的里程计和姿态信息
tf::Quaternion quat; 
double roll, pitch, yaw;
float init_position_x_take_off =0;
float init_position_y_take_off =0;
float init_position_z_take_off =0;
bool  flag_init_position = false;
nav_msgs::Odometry local_pos;
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg);

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

//回调函数接收无人机的里程计和姿态信息
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;
    //程序启动后获取一次最新的GPS和气压计漂移数据作为初始值
    if (flag_init_position==false && (local_pos.pose.pose.position.z!=0))
    {
		init_position_x_take_off = local_pos.pose.pose.position.x;
	    init_position_y_take_off = local_pos.pose.pose.position.y;
	    init_position_z_take_off = local_pos.pose.pose.position.z;
        flag_init_position = true;		    
    }
    //四元数转为欧拉角，后续程序使用
    tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);	
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
}


int main(int argc, char **argv)
{
    //初始化节点，ROSAPI接口
    ros::init(argc, argv, "offboard_single_position");
    
    //创建nh句柄，ROSAPI接口
    ros::NodeHandle nh;
  
    //创建订阅者，用于订阅无人机的当前飞行状态等信息
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);

    //创建发布者，发布无人机的期望位置
    ros::Publisher local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);
    
    //创建订阅者，订阅无人机的实时位置信息
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

    //创建无人机解锁客户端，用于想飞控请求解锁命令
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
 
    //创建模式切换客户端，用于ROS程序想底层飞控请求进入offbaord或者其他模式
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    //offboard模式下，需要保持2Hz以上频率的心跳包，此处设置为20Hz，可适当调整
    ros::Rate rate(20.0);

    //等待连接飞控，连接后再执行后续部分
    while(ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    //设置预发布位置，有了预发布位置，才能切入到offboard模式
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x =init_position_x_take_off + 0;
    pose.pose.position.y =init_position_y_take_off + 0;
    pose.pose.position.z =init_position_z_take_off + ALTITUDE;
     
    //发布者发布期望位置
    for(int i = 100; ros::ok() && i > 0; --i)
    {
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }

    //模式切换变量定义
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
    
    //解锁变量定义
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    //获取系统当前时间给变量last_request
    ros::Time last_request = ros::Time::now();
 
 	//此处满足一次请求进入offboard模式即可，官方例成循环切入offboard会导致无人机无法使用遥控器控制
    while(ros::ok())
    {
    	//请求进入OFFBOARD模式，每隔5秒请求一次
        if( current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)))
        {
            if( set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
            {
                ROS_INFO("Offboard enabled");
            }
           	last_request = ros::Time::now();
           	flag_init_position = false;		    
       	}
        else 
		{
			//请求解锁，每隔5秒请求一次
			if( !current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0)))
			{
		        if( arming_client.call(arm_cmd) && arm_cmd.response.success)
		       	{
		            ROS_INFO("Vehicle armed");
		        }
		        last_request = ros::Time::now();
		        flag_init_position = false;		    
			}
		}
	    
	    //1、添加高度判断，使得无人机跳出模式切换循环，误差小于0.5米即认为已经达到
	    if(fabs(local_pos.pose.pose.position.z- init_position_z_take_off -ALTITUDE)<0.5)
		{	
            //延时三秒后推出循环
			if(ros::Time::now() - last_request > ros::Duration(3.0))
			{
				break;
			}
		}
		//2、添加时间判断，使得无人机跳出模式切换循环
		if(ros::Time::now() - last_request > ros::Duration(8.0))
		{
			break;
		}
		//此处添加是为增加无人机的安全性能，在实际测试过程中，采用某款国产的GPS和飞控，气压计和GPS定位误差极大，
		//导致了无人机起飞后直接飘走，高度和位置都不正常，无法跳出模式循环，导致遥控且无法接管
		//因此增加了时间判断，确保无人机在切入offboard模式和解锁后，确保任何情况下，8秒后遥控器都能切入其他模式接管无人机	
		//注意：一定要确定GPS和飞控传感器都是正常的
		//注意：一定要确定GPS和飞控传感器都是正常的
		//注意：一定要确定GPS和飞控传感器都是正常的
		//注意：一定要确定GPS和飞控传感器都是正常的
		//注意：一定要确定GPS和飞控传感器都是正常的
			
		//发布期望位置信息
		pose.pose.position.x =init_position_x_take_off + 0;
		pose.pose.position.y =init_position_y_take_off + 0;
		pose.pose.position.z =init_position_z_take_off + ALTITUDE;
		local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }       
    
    // ==================== 直接强制锁桨（跳过所有安全） ====================
    ROS_ERROR("=== DIRECT FORCE DISARM - NO SAFETY CHECKS ===");
    
    // 1. 创建MAVLink命令客户端
    ros::ServiceClient cmd_long_client = nh.serviceClient<mavros_msgs::CommandLong>("mavros/cmd/command");
    
    // 2. 直接发送强制锁桨命令（不等待，不检查高度，不切换模式）
    ROS_ERROR("SENDING IMMEDIATE FORCE DISARM COMMAND...");
    
    bool disarm_success = false;
    
    // 连续发送5次确保接收
    for(int attempt = 0; attempt < 5 && !disarm_success; attempt++)
    {
        mavros_msgs::CommandLong force_cmd;
        force_cmd.request.command = 400;     // MAV_CMD_COMPONENT_ARM_DISARM
        force_cmd.request.param1 = 0.0;      // 0 = disarm (锁桨)
        force_cmd.request.param2 = 21196.0;  // Force flag (强制标志，跳过所有检查)
        force_cmd.request.param3 = 0.0;
        force_cmd.request.param4 = 0.0;
        force_cmd.request.param5 = 0.0;
        force_cmd.request.param6 = 0.0;
        force_cmd.request.param7 = 0.0;
        
        if(cmd_long_client.call(force_cmd))
        {
            if(force_cmd.response.success)
            {
                ROS_ERROR("=== FORCE DISARM SUCCESS! (Attempt %d/5) ===", attempt+1);
                disarm_success = true;
            }
            else
            {
                ROS_WARN("Force disarm rejected, result code: %d", force_cmd.response.result);
            }
        }
        else
        {
            ROS_WARN("Failed to call disarm service (Attempt %d/5)", attempt+1);
        }
        
        // 极短间隔重试
        if(!disarm_success && attempt < 4)
        {
            ros::Duration(0.05).sleep(); // 只等待0.05秒
        }
    }
    
    if(!disarm_success)
    {
        ROS_ERROR("All disarm attempts failed. Trying emergency methods...");
        
        // 紧急备用方案：使用原始解锁服务
        mavros_msgs::CommandBool disarm_cmd;
        disarm_cmd.request.value = false;
        
        // 尝试3次
        for(int i = 0; i < 3; i++)
        {
            if(arming_client.call(disarm_cmd) && disarm_cmd.response.success)
            {
                ROS_ERROR("=== EMERGENCY DISARM SUCCESS! ===");
                break;
            }
            ros::Duration(0.1).sleep();
        }
    }
    
    // 3. 锁桨后立即切换模式到STABILIZED（让遥控器可以接管）
    ROS_WARN("Switching to STABILIZED mode for safety");
    mavros_msgs::SetMode stabilize_mode;
    stabilize_mode.request.custom_mode = "STABILIZED";
    set_mode_client.call(stabilize_mode);
    
    // 4. 继续运行程序（心跳包）
    ROS_INFO("Force disarm sequence completed. Program continues...");
    while(ros::ok())
    {
        // 继续发布位置保持心跳包
        pose.pose.position.x = init_position_x_take_off;
        pose.pose.position.y = init_position_y_take_off;
        pose.pose.position.z = init_position_z_take_off + ALTITUDE;
        local_pos_pub.publish(pose);
        
        ros::spinOnce();
        rate.sleep();
    }
    
    return 0;
}