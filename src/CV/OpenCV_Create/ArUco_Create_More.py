#!/usr/bin/env python
"""
生成 Charuco 板图像用于测试
"""

import os
import cv2
import numpy as np

Num_Width = 5
NUM_Height = 7

SAVE_FOLDER = os.path.expanduser("~/Drone_ws_ROS1/src/CV/Picture")
if not os.path.exists(SAVE_FOLDER):
    os.makedirs(SAVE_FOLDER)
    print(f"创建文件夹：{SAVE_FOLDER}")
else:
    print("文件夹已经创建")

# 创建 Charuco 板
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
board = cv2.aruco.CharucoBoard((Num_Width, NUM_Height), 0.04, 0.02, aruco_dict)

# 生成板图像
board_image = board.generateImage((800, 600))
board_file = f"charuco_board_{Num_Width}x{NUM_Height}.jpg"
single_path_image = os.path.join(SAVE_FOLDER, board_file)
cv2.imwrite(single_path_image, board_image)
print(f"Charuco板图像已生成: {single_path_image}")

# 显示图像信息
print(f"图像尺寸: {board_image.shape}")
print("测试代码如下:")
print("python aruco_detect_board_charuco.py -i=charuco_board_5x7.jpg -w=5 -h=7 -d=10")