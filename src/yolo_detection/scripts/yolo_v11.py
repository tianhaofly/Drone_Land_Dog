#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
    修改自DT_Drone
    YOLOv11 ROS节点-实时目标检测
    功能：订阅摄像头图像，使用yolo11进行目标检测，发布检测结果
"""

import cv2#opencv库，用于图像处理
import torch#Pytorch，YOLO的深度学习
import rospy#ROS Python库，用于ROS的节点
import numpy as np#数值计算库
from ultralytics import YOLO#YOLOv11模型库
from time import time#时间测量

#ROS消息类型导入
from std_msgs.msg import Header#ROS头消息，包含时间戳和坐标信息
from sensor_msgs.msg import Image#ROS图像消息
from yolov11_ros_msgs.msg import BoundingBox, BoundingBoxes#自定义的检测消息

#YOLO检测类
class Yolo_Dect:
    def __init__(self):
        default_path = "/home/tianhaofly/Drone_ws_ROS1/src/yolo_detection/weights/best.pt"

        #导入参数
        weight_path = rospy.get_param('~weight_path', default_path)#YOLO模型权重信息
        image_topic = rospy.get_param('~image_topic','/iris/usb_cam/image_raw')#订阅的图像信息
        pub_topic = rospy.get_param('~pub_topic', '/yolov11/BoundingBoxes')#发布检测结果的话题
        self.camera_frame = rospy.get_param('~camera_frame', '')#相机坐标系名称
        conf =rospy.get_param('~conf', '0.8')#检测置信度阈值
        self.visualize = rospy.get_param('~visualize', 'True')#是否可视化窗口

        #判断是用CPU还是GPU
        if(rospy.get_param('/use_gpu','false')):
            self.device = 'cpu'
        else:
            self.device = 'cuda'

        #加载yolo模型
        self.model = YOLO(weight_path)#加载预训练的YOLO模型
        self.model.fuse()#融合模型层，优化推理速度

        self.model.conf = conf#设置模型置信度阈值
        self.color_image = Image()#存储接受到的ROS图像
        self.getImageStatus = False#标记是否接收到图像

        #类别为颜色字典
        self.classes_colors = {}

        #订阅摄像头话题，收到图像调用image_callback函数
        #queue_size = 1只保留最新的图像
        #buff_size = 52428800:缓冲区大小（50MB）
        self.color_sub = rospy.Subscriber(image_topic, Image, self.image_callback, queue_size=1, buff_size=52428800)

        #ROS发布器
        #发布检测结果
        self.position_pub = rospy.Publisher(pub_topic, BoundingBoxes, queue_size=1)
        #发布可视化图像
        self.image_pub = rospy.Publisher('/yolov11/detection_image', Image, queue_size=1)

        #阻塞反馈
        while(not self.getImageStatus):
            rospy.loginfo("waiting for image.")
            rospy.sleep(2)

    def image_callback(self,image):
        self.boundingBoxes = BoundingBoxes()
        self.boundingBoxes.header = image.header#复制图像的时间戳
        self.boundingBoxes.image_header = image.header
        self.getImageStatus = True

        #ROS图像转化为Opencv格式
        #np.frombuffer：将二进制数据转化为numpy格式
        #reshape：转化为（height，width，channel格式）
        self.color_image = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.width, -1)

        #BGR转RGB（YOLO通常使用RGB）
        self.color_image = cv2.cvtColor(self.color_image, cv2.COLOR_BGR2RGB)

        #YOLO推理检测
        #show=False:不显示YOLO自带的窗口
        #conf=0.3：检测置信度（覆盖了初始化的0.8）
        results = self.model(self.color_image, show=False, conf=0.3)

        #处理并显示结果
        self.dectshow(results,image.height,image.width)

        #等待3ms，保持窗口响应
        cv2.waitKey(3)

    """
        处理并显示检测结果
        参数：
        results：YOLO检测结果
        height:图像高度
        width：图像宽度
    """
    def dectshow(self, results, height, width):
        #绘制检测结果到图像上
        #plot()方法自动绘制检测框、标签等
        self.frame = results[0].plot()

        #计算并显示FPS
        #speed['inference']：推理时间（毫秒）
        print(str(results[0].speed['inference']))#输出推理时间
        fps = 1000.0 / results[0].speed['inference']#1000/推理时间（ms）
        cv2.putText(
            self.frame, #要绘制的图像
            f'FPS:{int(fps)}',#要显示的文本
            (20, 50),#文本左下角的位置（x,y)
            cv2.FONT_HERSHEY_SIMPLEX,#字体类型
            0.6,#字体缩放比例
            (0,255,0),#颜色（B，G，R）
            2,#线条粗细
            cv2.LINE_AA#抗锯齿
        )

        for result in results[0].boxes:#遍历每个检测框
            boundingBox = BoundingBox()#创建单个检测框的消息对象

            #获取坐标
            boundingBox.xmin = np.int64(result.xyxy[0][0].item())
            boundingBox.ymin = np.int64(result.xyxy[0][1].item())
            boundingBox.xmax = np.int64(result.xyxy[0][2].item())
            boundingBox.ymax = np.int64(result.xyxy[0][3].item())

            #获取类别名称
            #result.cls.item()#获取类别ID
            #results[0].names#类别名称字典{0:"person",1:"bicycle"}
            #results[0].names[0]:->person
            boundingBox.Class = results[0].names[result.cls.item()]

            #获取置信度
            #result.conf：置信度
            #.item()：从张量取出数值
            boundingBox.probability = result.conf.item()

            #添加到列表
            #self.boundingBoxes.bounding_boxes:是一个Python列表
            #.append(boundingBox)：把刚创建的检测框添加到列表末尾
            self.boundingBoxes.bounding_boxes.append(boundingBox)

        self.position_pub.publish(self.boundingBoxes)#发布检测框消息
        self.publish_image(self.frame, height, width)#发布可视化图像

        #显示检测窗口（如果启用可视化）
        if self.visualize:
            # cv2.imshow('YOLOv11', self.frame)
            new_width = width
            new_height = height
            #缩小图像显示,提高性能
            resized_frame_for_display = cv2.resize(self.frame, (new_width, new_height))
            cv2.imshow('YOLOv11',resized_frame_for_display)

    """
        发布可视化图像到ROS话题

        参数：
        imgdata:OpenCV图像（numpy数组）
        height:图像高度
        width:图像宽度
    """
    def publish_image(self, imgdata, height, width):
        image_temp = Image()#创建ROS图像消息

        #设置消息头
        header = Header(stamp=rospy.Time.now())#记录当前时间戳
        header.frame_id = self.camera_frame#当前坐标系
        
        #设置图像属性
        image_temp.height = height * 3
        image_temp.width = width * 3
        image_temp.encoding = 'bgr8'#BGR格式
        image_temp.data = np.array(imgdata).tobytes()

        #转化为图像数据
        image_temp.header = header
        image_temp.step = width * 3#每行的字节数

        #发布图像
        self.image_pub.publish(image_temp)

def main():
    rospy.init_node('yolov11_ros', anonymous=True)#初始化ros，anonymous=True：自动为节点添加唯一后缀，避免名称冲突

    #创建YOLO检测对象
    yolo_dect = Yolo_Dect()

    #ROS事件循环，保持节点到关闭
    rospy.spin()

if __name__=="__main__":
    main()








