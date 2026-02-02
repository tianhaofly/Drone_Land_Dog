#ifndef __LANDINGFSM_H
#define __LANDINGFSM_H

#include <ros/ros.h>//ROS1官方包
#include <std_msgs/Bool.h>
#include <mavros_msgs/State.h>//飞控状态 e.g.Position
#include <mavros_msgs/SetMode.h>//设置飞控模式服务
#include <mavros_msgs/CommandBool.h>//解锁上锁服务
#include <mavros_msgs/PositionTarget.h>//目标位置
#include <geometry_msgs/PoseStamped.h>//MAVROS时间戳
#include <nav_msgs/Odometry.h>//里程计信息
#include <tf/transform_listener.h>//坐标系监听变换
#include <tf/transform_datatypes.h>//tf数学库用于计算
#include <cmath>
#include <mavros_msgs/Mavlink.h>
#include <mavros_msgs/CommandLong.h>
#include <gazebo_msgs/ModelStates.h>

//宏定义
#define VEL_SET  0.1//速度设置
#define PHASE1_ERROR_LIMIT 0.2//第一阶段的误差
#define MAX_ERROR 0.15//最大误差
#define LANDING_HEIGHT 0.5//进入第三阶段的临界高度
#define INITIALIZED_ALTITUDE 5.0//初始化悬停高度

//PID控制类
class PDController{
    public:
    PDController(double p = 0.5, double d = 0.1, double o_limit = 2):
    kp(p),kd(d),prev_error(0),output_limit(o_limit),initialized(false){}//构造函数，pid参数初始化

    double calculate(double error);//计算输出值
    void reset();//重置pid
    void setParams(double p, double d);//设置pd参数
    void init();//初始化pd参数

    private:
        double kp, kd;//比例和微分系数
        double prev_error;//上一次误差
        ros::Time prev_time;//上一次计算时间
        double output_limit;//输出限幅
        bool initialized;//是否初始化时间
};

//状态积类
class LandingFSM{
    public:
        //状态积定义
        enum State_t{
            STATE_WAIT_CONNECT = 0,//等待连接
            STATE_TAKEOFF,//起飞阶段
            STATE_TRACK,//二维码追踪
            STATE_LAND,//降落阶段
            STATE_END,//结束
        };
        
        mavros_msgs::State current_state ;//飞控状态
        bool flag_init_position = false;//是否初始化位置
        
        LandingFSM(ros::NodeHandle&  nh, ros::NodeHandle& nh_private);//建立构造函数，全局句柄和私有句柄
        void process();//FSM处理函数

        private:
            //控制模式选择
            bool use_pd_control = true;//true:使用PD控制，false：Bang-Bang控制
            //PD控制器实例
            PDController pd_x,pd_y;//pd控制
            //标志位
            bool marker_found = false;//是否找到二维码
            bool landing_completed = false;//是否降落
            bool phase1_completed = false;//第一阶段是否完成
            bool phase2_completed = false;//第二阶段是否完成
            bool disarm_triggered = false;//是否锁桨

            //状态成员
            State_t state;//状态变量,飞行阶段变量
            ros::Time state_start_time;//状态开始时间
            ros::Time last_request;//最后请求时间
            ros::Time last_trust_time;//稳定计时器
            ros::Time last_marker_time;//最后看到二维码时间
            ros::Time disarm_start_time;


            //数据缓存
            mavros_msgs::PositionTarget setpoint_raw;//目标位置
            nav_msgs::Odometry local_pos;//当前位置

            //初始化位置
            float ALTITUDE = INITIALIZED_ALTITUDE;
            //检测到物体的坐标值
            double position_detec_x = 0;//相机坐标系：x向右
            double position_detec_y = 0;//相机坐标系：y向下
            double position_detec_z = 0;//相机坐标系：z向前
            //初始位置坐标
            double init_position_x_take_off = 0;//初始x轴坐标
            double init_position_y_take_off = 0;//初始y轴坐标
            double init_position_z_take_off = 0;//初始z轴坐标
            //最后的位置
            float last_position_x = 0;//最后x轴位置
            float last_position_y = 0;//最后y轴位置
            float last_position_z = 0;//最后z轴位置

            //x轴速度，y轴速度
            double velocity_x,velocity_y;

            //tf四元数，便于计算
            tf::Quaternion quat;    
            //欧拉角
            double roll,pitch,yaw;

            //狗的速度
            double go2w_speed_x;
            double go2w_speed_y;

            //回调函数
            void state_cb(const mavros_msgs::State::ConstPtr& msg);//飞控回调函数
            void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg);//里程计回调
            void ar_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);//二维码回调消息
            void gazebo_model_cb(const gazebo_msgs::ModelStates::ConstPtr& msg);//go2w速度回调信息

            //ROS订阅
            ros::Subscriber state_sub, local_pos_sub, ar_pos_sub, go2w_speed_sub;//飞控状态,本地位置,二维码信息

            //ROS发布
            ros::Publisher mavros_setpoint_pos_pub;//发布位置
            ros::Publisher mavlink_pub;            // MAVLink消息发布者

            //ROS服务
            ros::ServiceClient set_mode_client,arming_client;//设置模式服务,解锁上锁服务

};

#endif