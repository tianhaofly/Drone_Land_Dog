//以下代码参考南京超威飞机公司代码
#include <ros/ros.h>//ROS核心功能
#include <std_msgs/Bool.h>//Bool消息类型
#include <geometry_msgs/PoseStamped.h>//带时间戳的姿势信息
#include <mavros_msgs/CommandBool.h>//MAVROS解锁服务【解锁/上锁】
#include <mavros_msgs/SetMode.h>//MAVROS模式设置服务
#include <mavros_msgs/State.h>//MAVROS状态服务
#include <mavros_msgs/PositionTarget.h>//位置/速度目标代码
#include <cmath>//数学函数库
#include <tf/transform_listener.h>//TF坐标变换
#include <nav_msgs/Odometry.h>//里程计消息
#include <string>//字符串处理
#include <ar_track_alvar_msgs/AlvarMarkers.h>//ArUco标记检测消息

//宏定义，分别表示设置目标物体与无人机相对位置最大允许误差，无人机调整位置时的速度，无人机的飞行高度
#define MAX_ERROR 0.15//目标物体与无人机的相对位置最大允许误差（米）
#define VEL_SET   0.15//无人机调整位置的速度（米/秒）
#define ALTITUDE  1.5//无人机的飞行高度

using namespace std;//使用标准命名空间

bool  marker_found     = false;//是否检测到Aruco标记
int   current_target_id = 8;//当下Aruco的标记
float last_position_x = 0;//无人机最后记录的水平位置X
float last_position_y = 0;//无人机最后记录的水平位置Y

mavros_msgs::PositionTarget setpoint_raw;//MAVROS控制指令

//定义变量，用于接收无人机的里程计信息
tf::Quaternion quat; //四元数存储
double roll, pitch, yaw;//无人机姿态角（欧拉角）
float init_position_x_take_off =0;//起始初始位置X
float init_position_y_take_off =0;//起始初始位置Y
float init_position_z_take_off =0;//起始初始位置Z
bool  flag_init_position = false;//是否已获取初始位置标志
nav_msgs::Odometry local_pos;//无人机本地位置

/**
 * @brief 无人机本地位置回调函数
 * @param msg 订阅里程计相关信息
 * 功能：
 * 1、接受无人机实时位置
 * 2、记录起飞初始位置（仅第一次）
 * 3、将四元数转化为欧拉角
 */
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;//保存位置信息

	//首次接受有效高度，记录起飞位置
    if (flag_init_position==false && (local_pos.pose.pose.position.z!=0))
    {
		init_position_x_take_off = local_pos.pose.pose.position.x;//起始位置x作为初始化位置
	    init_position_y_take_off = local_pos.pose.pose.position.y;//起始位置y作为初始化位置
	    init_position_z_take_off = local_pos.pose.pose.position.z;//起始位置z作为初始化位置
        flag_init_position = true;	//初始化标志位为已记录	    
    }
	
	//	四元数转化为欧拉角
    tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
}

/**
 * @brief 无人机当下状态订阅的回调函数
 * @param msg 订阅无人机系统信息
 * @param current_state 返回当下状态
 */
mavros_msgs::State current_state; //记录下当下的状态 
void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;//将当下状态返回
}

ar_track_alvar_msgs::AlvarMarker marker;//记录识别二维码的时间戳、坐标系和序列号
//检测到的物体坐标值
double position_detec_x = 0;//检测到x坐标的值
double position_detec_y = 0;//检测到y坐标的值
double position_detec_z = 0;//检测到z坐标的值

/**
 * @brief 记录二维码的回调函数
 * @param msg 
 */
void ar_marker_cb(const ar_track_alvar_msgs::AlvarMarkers::ConstPtr &msg)
{
	int count = msg->markers.size();
	if(count!=0)
	{
		for(int i = 0; i<count; i++)
		{
			marker = msg->markers[i];			
			if(marker.id == current_target_id)
			{
				marker_found = true;
			}
		}

		//此处根本摄像头安装方向，进行静态坐标转换
        position_detec_x = marker.pose.pose.position.x;
        position_detec_y = marker.pose.pose.position.y;
        position_detec_z = marker.pose.pose.position.z; 
		printf("position_detec_x = %f\r\n",position_detec_x);
		printf("position_detec_y = %f\r\n",position_detec_y);
		printf("position_detec_z = %f\r\n",position_detec_z);
	}
	else
	{
		marker_found = false;
	}
}

//主函数入口
int main(int argc, char **argv)
{
    //初始化节点，名称为“ar_track_landing”
    ros::init(argc, argv, "ar_track_landing");
    
    //创建句柄
    ros::NodeHandle nh;
	 
	//订阅无人机状态话题
	ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 100, state_cb);
		
	//订阅无人机实时位置信息
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 100, local_pos_cb);
    
    //订阅实时位置信息
    ros::Subscriber ar_pos_sub = nh.subscribe("/ar_pose_marker", 100, ar_marker_cb);
			
	//发布无人机多维控制话题
    ros::Publisher  mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);   
		               
	//请求无人机解锁服务        
	ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
		
	//请求无人机设置飞行模式，本代码请求进入offboard
	ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    //循环频率
    ros::Rate rate(20.0); 
   
    //等待连接到PX4无人机
    while(ros::ok() && current_state.connected)
    {
        ros::spinOnce();//请求进入回调
        rate.sleep();//保持频率
    }

    setpoint_raw.type_mask = 1 + 2 + /*4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x =init_position_x_take_off + 0;
	setpoint_raw.position.y =init_position_y_take_off + 0;
	setpoint_raw.position.z =init_position_z_take_off + ALTITUDE;
	mavros_setpoint_pos_pub.publish(setpoint_raw);
 
	//发布初始位置点，建立mavros通信
    for(int i = 100; ros::ok() && i > 0; --i)
    {
		mavros_setpoint_pos_pub.publish(setpoint_raw);//发布初始位置
        ros::spinOnce();//处理回调
        rate.sleep();//等待
    }
    
    //请求offboard模式变量
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
 
    //请求解锁变量
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    
    ros::Time last_request         = ros::Time::now();
    ros::Time arrive_position_time = ros::Time::now();
   
    while(ros::ok())
    {
    	//请求进入OFFBOARD模式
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
			//请求解锁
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
	    //1、添加高度判断，使得无人机跳出模式切换循环
	    if(fabs(local_pos.pose.pose.position.z- init_position_z_take_off -ALTITUDE)<0.5)
		{	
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
		setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
		setpoint_raw.coordinate_frame = 1;
		setpoint_raw.position.x =init_position_x_take_off + 0;
		setpoint_raw.position.y =init_position_y_take_off + 0;
		setpoint_raw.position.z =init_position_z_take_off + ALTITUDE;	
	    last_position_x	= init_position_x_take_off;
	    last_position_y	= init_position_y_take_off;
		mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }   
	
    last_request = ros::Time::now();
    bool flag_arrive = false;
    while(ros::ok())
    {      
		//此处不等于0，表示识别到物体
		//printf("marker_found = %d\r\n",marker_found);
		//printf("last_position_x = %f\r\n",last_position_x);
		//printf("last_position_y = %f\r\n",last_position_y);
		
		//识别到二维码则采用速度控制，调整到正上方

		


		if(marker_found && flag_arrive==false)
        {
			if(fabs(position_detec_x) < MAX_ERROR && fabs(position_detec_y) < MAX_ERROR)
			{
				printf("111111111\r\n");
				flag_arrive = true;
			}
			//相比于位置控制，采用速度控制响应更快
			else
			{
				//摄像头朝下安装，因此摄像头的Z对应无人机的X前后方向，Y对应Y左右方向，Z对应上下
				//无人机左右移动速度控制
				if(position_detec_x >= MAX_ERROR)
				{
					setpoint_raw.velocity.y =  -VEL_SET;
				}					
				else if(position_detec_x <= -MAX_ERROR)
				{
					setpoint_raw.velocity.y =  VEL_SET;
				}	
				else
				{
					setpoint_raw.velocity.y =  0;
				}								  
				//无人机前后移动速度控制
				if(position_detec_y >= MAX_ERROR)
				{
					setpoint_raw.velocity.x =  -VEL_SET;
				}
				else if(position_detec_y <= -MAX_ERROR)
				{
					setpoint_raw.velocity.x =  VEL_SET;
				}
				else
				{
					setpoint_raw.velocity.x =  0;
				}
			    setpoint_raw.type_mask = 1 + 2 +/* 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
				setpoint_raw.coordinate_frame = 1;
				setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
			   // printf("setpoint_raw.velocity.x = %f\r\n",setpoint_raw.velocity.x);
			//	printf("setpoint_raw.velocity.y = %f\r\n",setpoint_raw.velocity.y);
			}
			last_position_x = local_pos.pose.pose.position.x;
			last_position_y = local_pos.pose.pose.position.y;				
		}
		//没识别到二维码，则保持当前位置不动
		else
		{
			setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
			setpoint_raw.coordinate_frame = 1;
			setpoint_raw.velocity.x =  0;
			setpoint_raw.velocity.y =  0;
			setpoint_raw.position.x =last_position_x;
			setpoint_raw.position.y =last_position_y;
			setpoint_raw.position.z =init_position_z_take_off + ALTITUDE;		
		}
		//此处使用高度低于起飞初始值，可以利用位置环的PID控制，有效的抵消风的影响
		if(flag_arrive == true)
		{
			printf("23456\r\n");
			setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
			setpoint_raw.coordinate_frame = 1;
			setpoint_raw.position.x =last_position_x;
			setpoint_raw.position.y =last_position_y;
			setpoint_raw.position.z =init_position_z_take_off - 1;		
		}				
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();
	}
    return 0;
}






