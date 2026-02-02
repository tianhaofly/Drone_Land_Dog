#include "LandingFSM.h"
#include "Tools.h"

/**
 * @brief 计算输出output
 * @param error:误差
 * @param output:输出
 */
double PDController::calculate(double error){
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

/**
 * @brief 重置误差和时间参数
 * @param 无输入输出
 */
void PDController::reset(){
    prev_error = 0;
    prev_time = ros::Time::now();
}

/**
 * @brief 设置pd值
 * @param p：比例系数
 * @param d:微分系数
 */
void PDController::setParams(double p, double d){
    kp = p;
    kd = d;
    reset();
}

/**
 * @brief 初始化
 * 无输入输出
 */
void PDController::init() {
if (!initialized) {
    prev_time = ros::Time::now();
    initialized = true;
}
}

/**
 * @brief 无人机降落状态积构造函数，初始化参数，提供订阅、发布、服务
 */
LandingFSM::LandingFSM(ros::NodeHandle&  nh, ros::NodeHandle& nh_private)
{
    //状态初始化
    state = STATE_WAIT_CONNECT;

    //读取pd参数
    double kp,kd;
    nh_private.param("pd_kp", kp, 0.83);
    nh_private.param("pd_kd", kd, 0.0001);
    nh_private.param("use_pd", use_pd_control, true);

    //显式初始化PD控制器
    pd.init();
    //设置PD参数
    pd.setParams(kp, kd);
    //显示PD参数
    ROS_INFO("PD Parameters:Kp=%.3f,kd=%.3f", kp, kd);
    ROS_INFO("Control Mode:%s", use_pd_control ? "PD_Control" : "Bang-Bang Control");

    //ROS订阅
    //注意在类内部订阅，必须使用特定语法并传入this指针
    state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 100 , &LandingFSM::state_cb, this);//订阅飞控状态
    local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 100, &LandingFSM::local_pos_cb, this);//订阅本地位置
    ar_pos_sub = nh.subscribe<geometry_msgs::PoseStamped>("/aruco/pose", 10 ,&LandingFSM::ar_pose_cb, this);//订阅二维码信息

    //ROS发布
    mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);//持续发送指令给飞控【mavros控制位置环，可以调pid】
    // ros::Publisher mavros_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local" ,100);//PX4控制一开始offboard的位置环

    //ROS服务
    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");//设置模式服务
    arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");//解锁上锁服务

    //初始化开始时间
    state_start_time = ros::Time::now();
    last_request = ros::Time::now();
    last_trust_time = ros::Time::now();
    last_marker_time = ros::Time::now();
}

/**
 * @brief 飞控回调函数
 * @param mavros_msgs::State::ConstPtr& msg：飞控类型
 */
void LandingFSM::state_cb(const mavros_msgs::State::ConstPtr& msg){//constptr智能指针 &引用 const只读 msg指向一个mavros_msgs::State
    current_state = *msg;//解引用，拷贝一份到当前状态
}

/**
 * @brief 里程计回调
 * @param const nav_msgs::Odometry::ConstPtr& msg:当前位置信息
 */
void LandingFSM::local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg){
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
void LandingFSM::ar_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){
    marker_found =true;
    //二维码相对于摄像头的位置
    position_detec_x = msg->pose.position.x;
    position_detec_y = msg->pose.position.y;
    position_detec_z = msg->pose.position.z;

    last_marker_time = ros::Time::now();

   ROS_INFO_THROTTLE(1.0, "Target Detected:X=%.3f, Y=%.3f, Z=%.3f",position_detec_x,position_detec_y,position_detec_z); //ROS日志函数，每秒发布1次，发布相对的x轴，y轴和z轴
}

/**
 * @brief 降落状态积
 * 等待连接->起飞->二维码追踪->降落->结束
 * STATE_WAIT_CONNECT = 0,//等待连接
 * STATE_TAKEOFF:起飞阶段
 * STATE_TRACK:二维码追踪
 * STATE_LAND:降落阶段
 * STATE_END:结束
 */
void LandingFSM::process(){
    //实时计算当前相对于地面的里程计高度
    double current_h = local_pos.pose.pose.position.z - init_position_z_take_off;
    switch(state){
        //等待连接并初始化
        case STATE_WAIT_CONNECT:{
            if (current_state.connected && flag_init_position){//如果已连接且位置已经初始化
                ROS_INFO("FCU_Connected.Initializing setpoints...");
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
                1：忽略 0：考虑 11 1100 0011
            */
            setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;//忽略速度和加速度，只控制位置
            setpoint_raw.coordinate_frame = 1;//LOCAL_NED
            setpoint_raw.position.x = init_position_x_take_off;
            setpoint_raw.position.y = init_position_y_take_off;
            setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

            //发送100次包建立offboard通信
            ros::Rate offboard_request_rate(20);
            for(int i = 100;ros::ok() && i > 0; --i)
            {
                ROS_INFO_THROTTLE(1.0, "Connecting PX4...");//1s发送一次
                mavros_setpoint_pos_pub.publish(setpoint_raw);
                ros::spinOnce();
                offboard_request_rate.sleep();
            }

            //初始化时间戳
            state_start_time = ros::Time::now();
            last_trust_time = ros::Time::now();
            last_request = ros::Time::now();
        
            //转化模式
            state = STATE_TAKEOFF;//跳转到起飞阶段
            ROS_INFO("Entering STATE_Takeoff.");

            break;
        }

        //起飞状态
        case STATE_TAKEOFF:{
            //创建变量
            //初始化起飞参数，创建切换到OFFBOARD模式的服务请求
            mavros_msgs::SetMode offb_set_mode;//创建解锁服务
            offb_set_mode.request.custom_mode = "OFFBOARD";//OFFBOARD
            //创建解锁变量
            mavros_msgs::CommandBool arm_cmd;
            arm_cmd.request.value = true;

            //尝试offboard并打开螺旋桨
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

            //设置起飞控制掩码
            setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;//控制位置、速度和偏航
            setpoint_raw.coordinate_frame = 1;
            setpoint_raw.position.x =init_position_x_take_off + 0;
            setpoint_raw.position.y =init_position_y_take_off + 0;	
            setpoint_raw.position.z =init_position_z_take_off + ALTITUDE;
            //记录最终坐标，防止下一阶段丢失目标悬停做准备
            last_position_x = local_pos.pose.pose.position.x;
            last_position_y = local_pos.pose.pose.position.y;

            //连续发布指令给飞控，否则飞控退出OFFBOARD模式
            setpoint_raw.header.stamp = ros::Time::now();
            mavros_setpoint_pos_pub.publish(setpoint_raw);

            //检查目标高度和超时保护
            //检查目标高度
            bool altitude_reached = fabs(current_h -ALTITUDE) < 0.3;//与目标值误差小于0.3m
            //超时保护
            bool takeoff_timeout = (ros::Time::now() - state_start_time)> ros::Duration(40.0) && current_state.mode == "OFFBOARD" && current_state.armed;//在offboard和打开油门情况下，超过误差高度5s

            if(takeoff_timeout){
                ROS_ERROR("Takeoff timeout.Safety protocol Triggered.Landing.");
                state = STATE_END;
                last_request = ros::Time::now();//降落重置时间
            }
            else if(altitude_reached){//如果到达某一高度
                //如果达到高度后，再等待3秒稳定时间，确保在正确高度
                if(ros::Time::now() - last_trust_time > ros::Duration(1.0))
                {
                    ROS_INFO("Altitude reached and stable. Start Tracking Marker.");
                    state = STATE_TRACK;
                    state_start_time = ros::Time::now();//重值人物即使器
                    last_request = ros::Time::now();//重置时间供追踪阶段使用
                } 
            }
            else{
                last_trust_time = ros::Time::now();
            }
            break;
        }
        
        case STATE_TRACK:{
            //检查二维码超时判定
            bool marker_timeout = (ros::Time::now() - last_marker_time) > ros::Duration(2.0);
            //计算当前误差
            //计算误差（目标是二维码在相机中心，即0位置）
            double error_x = 0 - position_detec_y;//相机Y方向误差->无人机x方向控制
            double error_y = 0 - position_detec_x;//相机x方向误差->无人机y方向控制

            //以对准下落
            if(marker_found && !marker_timeout){
                //若x轴和y轴都再误差范围内
                if((fabs(error_x) < MAX_ERROR) && fabs(error_y) < MAX_ERROR){
                    if(position_detec_z < 0.55){
                        ROS_INFO("Marker distance < 40cm.Preparing to DISARM");
                        state = STATE_LAND;
                    }
                    //如果对准了但距离还远，继续阶梯下降
                    else{
                        ALTITUDE -= 0.05; 
                        ROS_INFO_THROTTLE(1.0, "Centered, descending... Dist: %.2f", position_detec_z);
                    }
                setpoint_raw.type_mask = /*1 + 2 + 4 + */8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
				setpoint_raw.coordinate_frame = 1;
				setpoint_raw.position.x = last_position_x;
				setpoint_raw.position.y = last_position_y;
				setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;

                //重置PD控制器
                pd.reset();
                }

                //若在x轴和y轴范围外，寻找中心点
                else{
                    // 寻找中心点时，ALTITUDE 保持不变（即保持当前高度悬停对齐）
                    //根据原来的坐标系逻辑：
                    //相机x（二维码在右侧）->无人机先左移动（控制y轴）
                    //相机Y（二维码在左侧）->无人机先右移动（控制x轴）
                    // 设置控制指令 - 速度控制模式
                    setpoint_raw.type_mask = 1 + 2 + 64 + 128 + 256 + 512;  // 速度控制模式

                    if(use_pd_control){
                        //PD计算速度控制量
                        velocity_x = pd.calculate(error_x);
                        velocity_y = pd.calculate(error_y);
                        //PD控制模式
                        setpoint_raw.velocity.x = velocity_x;
                        setpoint_raw.velocity.y = velocity_y;
                        ROS_INFO_THROTTLE(0.5, "PD Control - Error: (%.3f, %.3f), Velocity: (%.3f, %.3f)", 
                                        error_x, error_y, velocity_x, velocity_y);
                    }
                else{
                    //Bang-Bang控制
                    //无人机和摄像头坐标系相反，在二维码右侧,往左移动

                    if(position_detec_x > MAX_ERROR)            setpoint_raw.velocity.y = -VEL_SET;
                    //在二维码左侧，往右移动
                    else if(position_detec_x < -MAX_ERROR)      setpoint_raw.velocity.y = VEL_SET;
                    //正好在中间，不移动
                    else                                         setpoint_raw.velocity.y = 0;

                    if(position_detec_y > MAX_ERROR)            setpoint_raw.velocity.x = -VEL_SET;
                    else if(position_detec_y < -MAX_ERROR)      setpoint_raw.velocity.x = VEL_SET;
                    else                                        setpoint_raw.velocity.x = 0;

                    ROS_DEBUG_THROTTLE(0.5,"Adjusting:vx=%.2f, vy=%.2f", setpoint_raw.velocity.x, setpoint_raw.velocity.y);
                }
                setpoint_raw.coordinate_frame = 1;
                setpoint_raw.velocity.x = velocity_x;
                setpoint_raw.velocity.y = velocity_y;
                setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
                //更新最后位置，防止二维码丢失乱飞
                last_position_x = local_pos.pose.pose.position.x;
                last_position_y = local_pos.pose.pose.position.y;
                }
            }
            //丢失目标，原地悬停
            else{
            //没看到二维码：悬停在最后已知位置
            setpoint_raw.type_mask = 64 + 128 + 256 + 512;
            setpoint_raw.coordinate_frame = 1;//LOCAL_NED
            setpoint_raw.velocity.x = 0;
            setpoint_raw.velocity.y = 0;
            setpoint_raw.position.x = last_position_x;
            setpoint_raw.position.y = last_position_y;
            setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
            ROS_WARN_THROTTLE(2.0, "No marker visible, holding position.");
            }

            // 更新高度指令并发布
            setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
            setpoint_raw.header.stamp = ros::Time::now();
            setpoint_raw.coordinate_frame = 1; // LOCAL_NED
            mavros_setpoint_pos_pub.publish(setpoint_raw);
            break;
        }

        case STATE_LAND:{
            // 1. 创建上锁服务请求 (CommandBool)
            mavros_msgs::CommandBool arm_cmd;
            arm_cmd.request.value = false; // false 表示上锁 (DISARM)

            // 2. 发送上锁请求
            if (current_state.armed) {
            if (arming_client.call(arm_cmd) && arm_cmd.response.success) {
                ROS_INFO("Target Reached (<40cm). Disarming Motors on Robot Dog...");
                state = STATE_END; // 成功上锁后进入结束状态
            } else {
                ROS_ERROR_THROTTLE(1.0, "Failed to Disarm! Check Safety Switch.");
            }
             } else {
            state = STATE_END; // 如果已经锁了，直接结束
            }

            // 3. 上锁瞬间，依然要保持最后的姿态指令，防止在停桨那一刻乱动
            setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512; 
            setpoint_raw.position.x = last_position_x;
            setpoint_raw.position.y = last_position_y;
            setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
            setpoint_raw.header.stamp = ros::Time::now();
            mavros_setpoint_pos_pub.publish(setpoint_raw);
            break;
        }

        case STATE_END:{
            ROS_INFO_ONCE("Mission Complete. Standing by.");
            break;
        }
    }
}

    
