#include "ros/ros.h"
#include "sensor_msgs/Image.h"
#include "cv_bridge/cv_bridge.h"
#include <opencv2/opencv.hpp>
#include "opencv2/highgui/highgui.hpp"
#include <opencv2/aruco.hpp>
#include <geometry_msgs/PoseStamped.h>

#include <iostream>
#include <chrono>
#include <yaml-cpp/yaml.h>
#include "Tools.h"

cv::Mat frame;  //存储当前图像帧
//初始化frame时不指定分辨率和类型，这样保证程序可以接受任意分辨率的图片，以及rgb图或者灰度图。  
//cv::Mat frame = cv::Mat( 480, 640, CV_8UC3, cv::Scalar(0));;

/**
 * @brief 图像回调函数，接受相机数据
 * @param msg ROS图像消息指针
 * @note 使用throttle限制日志输出频率，避免日志过多
 */
void cam_imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        cv_bridge::CvImagePtr cv_ptr;
        //cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);//将ROS图像转换为opencv个时，RGB8彩色格式
        //cv::Mat left_gray_image = cv_ptr->image;
        frame = cv_ptr->image;//存储到全局变量

        // 在这里可以对灰度图像进行处理
        // 比如显示图像信息
        ROS_INFO("Received a %d x %d image", frame.cols, frame.rows);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }
}



int main(int argc, char **argv)
{
    ros::init(argc, argv, "aruco_det_node");
    ros::NodeHandle n;
    ros::NodeHandle nh1("~");

    int dictionary_id;
    int aruco_id;
    float aruco_length;
    std::string camera_param_path;
    std::string sub_image_topic;

    nh1.param<int>("dictionary_id", dictionary_id, 10);
    nh1.param<int>("aruco_id", aruco_id, 19);
    nh1.param<float>("aruco_length", aruco_length, 0.3);
    nh1.param<std::string>("camera_param_path", camera_param_path, "/home/tianhaofly/Drone_ws_ROS1/src/qr_landing/config/camera.yaml");
    nh1.param<std::string>("sub_image_topic", sub_image_topic, "/iris/usb_cam/image_raw");

    //建立两个低通滤波器（alpha=0.25)
    LowPassFilter lpf_x(0.80);
    LowPassFilter lpf_y(0.50);

    // 创建一个发布图像消息的发布者
    ros::Publisher aruco_det_image_pub = n.advertise<sensor_msgs::Image>("aruco_det_image", 10);
    ros::Publisher aruco_pose_pub = n.advertise<geometry_msgs::PoseStamped>("/aruco/pose", 10);
    ros::Publisher aruco_filtered_pose_pub = n.advertise<geometry_msgs::PoseStamped>("/aruco/pose_filtered", 10);

    // 订阅图像话题
    //ros::Subscriber cam_sub = n.subscribe("/iris/usb_cam/image_raw", 1, cam_imageCallback);
    ros::Subscriber cam_sub = n.subscribe(sub_image_topic, 1, cam_imageCallback);


    // 创建一个CvBridge对象
    cv_bridge::CvImage cv_image;

    //int aruco_id = 19;  //指定要检测的aruco二维码id  
    //float aruco_length = 0.05;  //二维码边长，单位米

    // 定义ArUco字典和参数
    //aruco字典序号可参考 https://docs.opencv.org/3.4/dc/df7/dictionary_8hpp.html  
    //cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    //cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(10);
    cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(dictionary_id);
    cv::Ptr<cv::aruco::DetectorParameters> parameters = cv::aruco::DetectorParameters::create();

    // 加载 YAML 文件
    //YAML::Node config = YAML::LoadFile("/home/maxi/maxi_aruco_det_ws/src/maxi_aruco_det_pkg/config/camera.yaml");
    YAML::Node config = YAML::LoadFile(camera_param_path);

    // 读取参数值
    double fx = config["fx"].as<double>();
    double fy = config["fy"].as<double>();
    double cx = config["x0"].as<double>();
    double cy = config["y0"].as<double>();

    double k1 = config["k1"].as<double>();
    double k2 = config["k2"].as<double>();
    double p1 = config["p1"].as<double>();
    double p2 = config["p2"].as<double>();
    double k3 = config["k3"].as<double>();

    //double fx = 406.932130;
    //double fy = 402.678201;
    //double cx = 316.629381;
    //double cy = 242.533947;

    //double k1 = 0.039106;
    //double k2 = -0.056494;
    //double p1 = -0.000824;
    //double p2 = 0.092161;
    //double k3 = 0.0;

    cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) << 
    fx, 0, cx,
    0, fy, cy,
    0, 0, 1);

    cv::Mat distCoeffs = (cv::Mat_<double>(5, 1) << k1, k2, p1, p2, k3);

    ros::Rate loop_rate(30);  // 设置发布频率
    while (ros::ok())
    {

        //没有frame.empty()这个判断，frame为空时cvtColor会报错。  
        if(!frame.empty())
        {
        // 转换为灰度图像
        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        //opencv已经有现成的aruco二维码检测函数了，分为了两个步骤，先提前角点，再根据二维码角点估计相对位姿，分成两个函数我仔细想想也是有必要的，对于那种一张图里面有多张二维码时自己好灵活处理一些，同时，也方便了我们自己想弄PnP的，正好就直接用提取好的角点再用solvePnP函数算即可。

        // 检测ArUco二维码
        std::vector<int> markerIds;  //因为可能检测到多个aruco二维码，所以是vector类型。  
        std::vector<std::vector<cv::Point2f>> markerCorners, rejectedCandidates;
        cv::aruco::detectMarkers(gray, dictionary, markerCorners, markerIds, parameters, rejectedCandidates);

        // 绘制检测结果
        if (markerIds.size() > 0)
        {
            cv::aruco::drawDetectedMarkers(frame, markerCorners, markerIds);

            //float aruco_length = 0.05;  //二维码边长，单位米
            // 估计相机姿态
            std::vector<cv::Vec3d> rvecs, tvecs;
            cv::aruco::estimatePoseSingleMarkers(markerCorners, aruco_length, cameraMatrix, distCoeffs, rvecs, tvecs);

            //tvecs是aruco二维码中心点在相机坐标系下的坐标 参考：https://blog.csdn.net/weixin_46450859/article/details/133799263  
            //rvecs应该是二维码坐标系在相机系下的旋转
            // 绘制相对位姿
            for (int i = 0; i < markerIds.size(); ++i)
            {
                cv::aruco::drawAxis(frame, cameraMatrix, distCoeffs, rvecs[i], tvecs[i], 0.1);
            }

            // 要查找的二维码id
            //int aruco_id = 19;

            // 使用 std::find 在 vector 中查找值aruco_id
            auto it = std::find(markerIds.begin(), markerIds.end(), aruco_id);

            // 检查是否找到
            if (it != markerIds.end()) {
               // 找到值的索引
               int index = std::distance(markerIds.begin(), it);
               std::cout << "aruco_id " << aruco_id << " found at index: " << index << std::endl;

            geometry_msgs::PoseStamped aruco_det_pose;

            double raw_x = tvecs[index][0];
            double raw_y = tvecs[index][1];
            double raw_z = tvecs[index][2];

            //接入低通滤波器
            double filtered_x = lpf_x.apply(raw_x);
            double filtered_y = lpf_y.apply(raw_y);

            // 取出对应旋转向量
            cv::Mat rotation_vector = (cv::Mat_<double>(3, 1) << rvecs[index][0], rvecs[index][1], rvecs[index][2]);
            // 将旋转向量转换为旋转矩阵
            cv::Mat rotation_matrix;
            cv::Rodrigues(rotation_vector, rotation_matrix);

            // 旋转矩阵转为四元数
            double w = std::sqrt(1 + rotation_matrix.at<double>(0, 0) + rotation_matrix.at<double>(1, 1) + rotation_matrix.at<double>(2, 2)) / 2;
            double qx = (rotation_matrix.at<double>(2, 1) - rotation_matrix.at<double>(1, 2)) / (4 * w);
            double qy = (rotation_matrix.at<double>(0, 2) - rotation_matrix.at<double>(2, 0)) / (4 * w);
            double qz = (rotation_matrix.at<double>(1, 0) - rotation_matrix.at<double>(0, 1)) / (4 * w);

            ros::Time now = ros::Time::now();

            //发布raw数据
            geometry_msgs::PoseStamped aruco_pose;
            aruco_pose.header.stamp = now;
            aruco_pose.header.frame_id = "camera_link";
            aruco_pose.pose.position.x = raw_x;
            aruco_pose.pose.position.y = raw_y;
            aruco_pose.pose.position.z = raw_z;
            aruco_pose.pose.orientation.x = qx;
            aruco_pose.pose.orientation.y = qy;
            aruco_pose.pose.orientation.z = qz;
            aruco_pose.pose.orientation.w = w;
            aruco_pose_pub.publish(aruco_pose);

            //发布filter话题
            geometry_msgs::PoseStamped filtered_msg;
            filtered_msg.header = aruco_pose.header;
            filtered_msg.pose.position.x = filtered_x;
            filtered_msg.pose.position.y = filtered_y;
            filtered_msg.pose.position.z = raw_z;
            filtered_msg.pose.orientation = aruco_pose.pose.orientation;
            aruco_filtered_pose_pub.publish(filtered_msg);  

            } else {
               std::cout << "aruco_id " << aruco_id << " not found in the vector markerIds." << std::endl;
               lpf_x.reset();
               lpf_y.reset();
            }

        }

        cv_image.image = frame;
        //cv_image.encoding = "mono8";  //灰度图这里注意用mono8
        //cv_image.encoding = "mono16";
        cv_image.encoding = "bgr8";
        sensor_msgs::ImagePtr img_msg = cv_image.toImageMsg();

        aruco_det_image_pub.publish(img_msg);
        }
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}




