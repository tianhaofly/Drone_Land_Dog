#!/usr/bin/env python

"""
生成一个简单的ArUco
"""

import cv2
import os#操作系统目录
import numpy as np#大型矩阵等计算数据库，number_python，np是重命名

Num = 23#选择生成二维码的id

#建立保存图片的文件夹，保存在Picture路径下
#第一步，路径初始化
SAVE_FOLDER = os.path.expanduser("~/Drone_ws_ROS1/src/CV/Picture")
#第二步,生成文件夹
if not os.path.exists(SAVE_FOLDER):#如果文件夹不存在
    os.makedirs(SAVE_FOLDER)
    print(f"创建保存文件夹:{SAVE_FOLDER}")
else:
    print("文件夹已经生成")

#生成二维码
#选择二维码库
#getPredefinedDictionary:获取Aruco字典
#-6*6：，每个标记由6*6的像素点组成
#-50：字典中包含50个不同的标记
#10对应改字典的标记
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)
#在相应的二维码库中生成二维码
#在选择的二维码库选择23号标记的二维码，生成的像素是400pixels
marker_image = cv2.aruco.generateImageMarker(aruco_dict,Num,400)
print("二维码生成成功")

#保存到指定文件夹
jpg_file = f"{Num}_Marker.jpg"
#构建保存路径
single_path_image = os.path.join(SAVE_FOLDER, jpg_file)
#保存文件到路径中
cv2.imwrite(single_path_image,marker_image)

#检测二维码
#生成一个detector的检测器对象
detector = cv2.aruco.ArucoDetector(aruco_dict)
#返回ArUco的标记值
#corners:检测到的四个角的坐标
#ids：检测到的标记ID
#rejected：被拒绝的候选区域（可能是误检测）
corners, ids, rejected = detector.detectMarkers(marker_image)



