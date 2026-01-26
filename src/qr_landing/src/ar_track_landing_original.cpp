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

//PID控制类
class PDController{
    private:
        double kp, kd;//比例和微分系数
        double prev_error;//上一次误差
        ros::Time prev_time;//上一次计算时间
        double output_limit;//输出限幅
        bool initialized;

    public:
        PDController(double p = 0.5, double d = 0.1, double o_limit = 2):
        kp(p),kd(d),prev_error(0),output_limit(o_limit),initialized(false){
            // prev_time = ros::Time::now();
        }

        double calculate(double error){
            if(!initialized){
                //第一次调用时初始化
                prev_time = ros::Time::now();
                initialized = true;
            }

            ros::Time now = ros::Time::now();
            double dt = (now - prev_time).toSec();

            if(dt <= 0 || dt > 0.2) dt = 0.05;

            //微分项
            double derivative = 0;
            if(dt > 1e-6){//避免处以0
                derivative = (error - prev_error) / dt;
            }

            //PD计算
            double output = kp * error + kd * derivative;

            //输出限幅
            if(output > output_limit) output = output_limit;
            if(output < -output_limit) output = -output_limit;

            //更新状态 
            prev_error = error;
            prev_time = now;

            return output;
        }

        void reset(){
            prev_error = 0;
            prev_time = ros::Time::now();
        }

        void setParams(double p, double d){
            kp = p;
            kd = d;
            reset();
        }

        // 添加显式初始化方法
        void init() {
        if (!initialized) {
            prev_time = ros::Time::now();
            initialized = true;
        }
    }
};

//宏定义
#define VEL_SET  0.1//速度设置
#define MAX_ERROR 0.2//最大误差
#define LANDING_HEIGHT 0.2//锁桨高度

using namespace std;

//PD控制器实例
PDController pd_x(0,0,2);//x轴pd控制
PDController pd_y(0,0,2);//y轴pd控制
//tf四元数，便于计算
tf::Quaternion quat;
//初始化位置
float ALTITUDE = 3.9;
float init_position_x_take_off = 0;//初始化x轴
float init_position_y_take_off = 0;//初始化y轴
float init_position_z_take_off = 0;//初始化z轴
//标志位
bool flag_init_position = false;//是否初始化位置
bool marker_found = false;//是否找到二维码
bool flag_arrive = false;//是否到达正上方  false = 还未到达  true  = 已到达正上方
bool landing_completed = false;//是否降落
bool disarm_triggered = false;//是否锁桨
mavros_msgs::State current_state;//飞控状态
mavros_msgs::PositionTarget setpoint_raw;//目标位置
nav_msgs::Odometry local_pos;//当前位置
//检测到物体的坐标值
double position_detec_x = 0;//相机坐标系：x向右
double position_detec_y = 0;//相机坐标系：y向下
double position_detec_z = 0;//相机坐标系：z向前
//最后的位置
float last_position_x = 0;
float last_position_y = 0;
//欧拉角
double roll,pitch,yaw;

//控制模式选择
bool use_pd_control = true;//true:使用PD控制，false：Bang-Bang控制

/**
 * @brief 飞控回调函数
 * @param mavros_msgs::State::ConstPtr& msg：飞控类型
 */
void state_cb(const mavros_msgs::State::ConstPtr& msg)//constptr智能指针 &引用 const只读 msg指向一个mavros_msgs::State
{
    current_state = *msg;//解引用，拷贝一份到当前状态
}

/**
 * @brief 里程计回调
 * @param const nav_msgs::Odometry::ConstPtr& msg:当前位置信息
 */
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;
    if(flag_init_position == false && local_pos.pose.pose.position.z != 0)//飞机未初始化，且初始位置不为0
    {
        init_position_x_take_off = local_pos.pose.pose.position.x;
        init_position_y_take_off = local_pos.pose.pose.position.y;
        init_position_z_take_off = local_pos.pose.pose.position.z;
        flag_init_position = true;
    }
    tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);//ROS坐标转换为TF坐标
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);//转化为欧拉角
}

/**
 * @brief 二维码回调消息
 * @param const geometry_msgs::PoseStamped::ConstPtr& msg:二维码时间戳消息
 */
void ar_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    marker_found =true;
    //二维码相对于摄像头的位置
    position_detec_x = msg->pose.position.x;
    position_detec_y = msg->pose.position.y;
    position_detec_z = msg->pose.position.z;

   ROS_INFO_THROTTLE(1.0, "Target Detected:X=%.3f, Y=%.3f, Z=%.3f",position_detec_x,position_detec_y,position_detec_z); //ROS日志函数，每秒发布1次，发布相对的x轴，y轴和z轴
}

/**
 * @brief 锁定电机
 */
// bool disarm_vehicle(ros::Ser)

int main(int argc, char **argv)
{
    ros::init(argc,argv,"ar_track_landing");//ROS初始化
    ros::NodeHandle nh;//建立句柄
    ros::NodeHandle nh_private("~");//建立私人句柄

    //读取pd参数
    double kp,kd;
    nh_private.param("pd_kp", kp, 0.92);
    nh_private.param("pd_kd", kd, 0.12);
    nh_private.param("use_pd", use_pd_control, true);

    //显式初始化PD控制器
    pd_x.init();
    pd_y.init();

    //设置PD参数
    pd_x.setParams(kp, kd);
    pd_y.setParams(kp, kd);

    ROS_INFO("PD Parameters:Kp=%.3f,kd=%.3f", kp, kd);
    ROS_INFO("Control Mode:%s", use_pd_control ? "PD_Control" : "Bang-Bang Control");

    //ROS订阅
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 100 , state_cb);//订阅飞控状态
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 100, local_pos_cb);//订阅本地位置
    ros::Subscriber ar_pos_sub = nh.subscribe<geometry_msgs::PoseStamped>("/aruco/pose", 10 ,ar_pose_cb);//订阅二维码信息

    //ROS发布
    ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);//持续发送指令给飞控【mavros控制位置环，可以调pid】
    // ros::Publisher mavros_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local" ,100);//PX4控制一开始offboard的位置环

    //ROS服务
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");//设置模式服务
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");//解锁上锁服务

    ros::Rate rate(20);

    while(ros::ok() && !current_state.connected)
    {
        ROS_INFO_THROTTLE(1.0, "Waiting for FCU connection...");
        ros::spinOnce();//执行回调函数
        rate.sleep();//以特定频率执行
    }

    //初始化控制指令
    /**type_mask掩码
        uint16 IGNORE_PX=1
        uint16 IGNORE_PY=2
        uint16 IGNORE_PZ=4
        uint16 IGNORE_VX=8
        uint16 IGNORE_VY=16
        uint16 IGNORE_VZ=32
        uint16 IGNORE_AFX=64
        uint16 IGNORE_AFY=128
        uint16 IGNORE_AFZ=256
        uint16 FORCE=512  FORCE=1 强制模式，解锁前也能控制 FORCE = 0 正常模式，需要解锁控制
        uint16 IGNORE_YAW=1024
        uint16 IGNORE_YAW_RATE=2048
     */
    //1：忽略 0：考虑 11 1100 0011
    setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;//忽略速度和加速度，只控制位置
    setpoint_raw.coordinate_frame = 1;//LOCAL_NED
    setpoint_raw.position.x = init_position_x_take_off;
    setpoint_raw.position.y = init_position_y_take_off;
    setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

    //发送初始化指令建立连接
    for(int i = 100;ros::ok() && i > 0; --i)
    {
        ROS_INFO_THROTTLE(1.0, "Connecting PX4...");//1s发送一次
        mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }

    //创建切换到OFFBOARD模式的服务请求
    mavros_msgs::SetMode offb_set_mode;//创建解锁服务
    offb_set_mode.request.base_mode = 216;
    offb_set_mode.request.custom_mode = "OFFBOARD";//OFFBOARD

    //创建解锁的时间
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    //记录当前时间，用于控制模式切换和解锁的请求频率
    ros::Time last_request = ros::Time::now();

    //起飞阶段主循环
    while(ros::ok())
    {
        //1、切换到OFFBOARD模式
        if(current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)))//如果当前模式不是“OFFBOARD”，且离上一次请求大于5s
        {
            if(set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)//1、服务调用成功 2、飞控确认收到模式切换指令
            {
                ROS_INFO("Offboard Enabled.");//切换成功，打印信息
            }
            last_request = ros::Time::now();//记录时间戳，防止频繁请求
        }
        else //如果已经是OFFBOARD模式
        {
            //2、解锁无人机
            if(!current_state.armed && (ros::Time::now()-last_request > ros::Duration(5.0)))
            {
                if(arming_client.call(arm_cmd) && arm_cmd.response.success)//1、服务调用成功 2、解锁成功
                {
                    ROS_INFO("Vehicle armed");
                }

                last_request = ros::Time::now();//更新时间戳
            }
        }


        //3、检查是否到达目标高度
        if(fabs(local_pos.pose.pose.position.z - init_position_z_take_off -ALTITUDE) < 0.5)//与目标值误差小于0.3m
        {
            //如果达到高度后，再等待3秒稳定时间，确保在正确高度
            if(ros::Time::now() - last_request > ros::Duration(3.0))
            {
                break;//跳出起飞阶段，进入下一个阶段
            } 
        }

        //4、超时保护机制
        if(ros::Time::now() - last_request > ros::Duration(10.0) && current_state.mode == "OFFBOARD" && current_state.armed)
        {
            break;//强制跳出，进入后面的代码
        }

		setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
		setpoint_raw.coordinate_frame = 1;
		setpoint_raw.position.x =init_position_x_take_off + 0;
		setpoint_raw.position.y =init_position_y_take_off + 0;
		last_position_x = local_pos.pose.pose.position.x;
		last_position_y = local_pos.pose.pose.position.y;	
		setpoint_raw.position.z =init_position_z_take_off + ALTITUDE;
        
        //连续发布指令给飞控，否则飞控退出OFFBOARD模式
        mavros_setpoint_pos_pub.publish(setpoint_raw);
        //处理回调函数
        ros::spinOnce();
        rate.sleep();//根据频率循环
    }

    //起飞阶段完成，开始二维码追踪阶段
    ROS_INFO("Start Tracking Marker...");

    //重置操作，用于追踪时间控制
    last_request = ros::Time::now();

    //二维码降落循环
    while(ros::ok())
    {
        //1、检测到二维码，且并不在二维码正上方
        if(marker_found && flag_arrive == false)
        {
            if(fabs(position_detec_x) < MAX_ERROR && fabs(position_detec_y) < MAX_ERROR)
            {
                ROS_INFO("Arrived at target!Preparing Descent.");
				//记录水平位置，防止风或者GPS误差
				last_position_x = local_pos.pose.pose.position.x;
				last_position_y = local_pos.pose.pose.position.y;				
				//此处添加高度判断，如果高度小于1M则进入降落模式，否则进行动态调整，每次降低0.5米高度进行一次调整
				if(ALTITUDE< 2 )
				{
					flag_arrive = true;
				}
				//递减降低高度降落
				else
				{
				 	ALTITUDE = ALTITUDE - 0.1;
				}
				setpoint_raw.type_mask = 1 + 2 +/* 4 + 8 + 16 + 32 +*/ 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
				setpoint_raw.coordinate_frame = 1;
				setpoint_raw.position.x = last_position_x;
				setpoint_raw.position.y = last_position_y;
				setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

                //重置PD控制器
                pd_x.reset();
                pd_y.reset();
            }
            else//还未到正上方，需要调整位置
            {
                if(use_pd_control)
                {
                    //PD控制模式
                    //根据原来的坐标系逻辑：
                    //相机x（二维码在右侧）->无人机先左移动（控制y轴）
                    //相机Y（二维码在左侧）->无人机先右移动（控制x轴）

                    //计算误差（目标是二维码在相机中心，即0位置）
                    double error_x = 0 - position_detec_y;//相机Y方向误差->无人机x方向控制
                    double error_y = 0 - position_detec_x;//相机x方向误差->无人机y方向控制

                    //PD计算速度控制量
                    double velocity_x = pd_x.calculate(error_x);
                    double velocity_y = pd_y.calculate(error_y);

                    // 设置控制指令 - 速度控制模式
                    setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 512;  // 速度控制模式
                    setpoint_raw.coordinate_frame = 1;
                    setpoint_raw.velocity.x = velocity_x;
                    setpoint_raw.velocity.y = velocity_y;
                    setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

                    ROS_INFO_THROTTLE(0.5, "PD Control - Error: (%.3f, %.3f), Velocity: (%.3f, %.3f)", 
                                     error_x, error_y, velocity_x, velocity_y);
                }
                else
                {
                    //无人机和摄像头坐标系相反，在二维码右侧,往左移动
                    if(position_detec_x > MAX_ERROR)            setpoint_raw.velocity.y = -VEL_SET;
                    //在二维码左侧，往右移动
                    else if(position_detec_x < -MAX_ERROR)      setpoint_raw.velocity.y = VEL_SET;
                    //正好在中间，不移动
                    else                                         setpoint_raw.velocity.y = 0;

                    if(position_detec_y > MAX_ERROR)            setpoint_raw.velocity.x = -VEL_SET;
                    else if(position_detec_y < -MAX_ERROR)      setpoint_raw.velocity.x = VEL_SET;
                    else                                         setpoint_raw.velocity.x = 0;
                    
                    setpoint_raw.type_mask = 1 + 2 +/* 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
                    setpoint_raw.coordinate_frame = 1;
                    setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

                    ROS_DEBUG_THROTTLE(0.5,"Adjusting:vx=%.2f, vy=%.2f", setpoint_raw.velocity.x, setpoint_raw.velocity.y);
                }

                //更新最后位置，防止二维码丢失乱飞
                last_position_x = local_pos.pose.pose.position.x;
                last_position_y = local_pos.pose.pose.position.y;
            }
        }
        else
        {
            //没看到二维码：悬停在最后已知位置
            setpoint_raw.type_mask = 1 +2 + 64 + 128 + 256 + 512;
            setpoint_raw.coordinate_frame = 1;//LOCAL_NED
            setpoint_raw.velocity.x = 0;
            setpoint_raw.velocity.y = 0;
            setpoint_raw.position.x = last_position_x;
            setpoint_raw.position.y = last_position_y;
            setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
            ROS_WARN_THROTTLE(2.0, "No marker visible, holding position.");
        }

    // //降落
    if(flag_arrive == true)
    {
        ROS_INFO_THROTTLE(2.0, "Descending...");
        setpoint_raw.type_mask = 1 + 2 + 64 + 128 + 256 + 512;
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = last_position_x;
        setpoint_raw.position.y = last_position_y;
        setpoint_raw.position.z = -10.0;//检测一个负高度保证落地，PX4会自动检测地面
    }

    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    }

    return 0;

}
