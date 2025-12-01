#!/usr/bin/env python
"""
Charuco板快速检测 - 极简版本
"""

import cv2 as cv
import numpy as np

# 直接在这里修改参数
board_size = (5, 7)          # 板子尺寸
camera_id = 0                # 摄像头ID

def quick_charuco_test():
    # 创建检测器
    aruco_dict = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_6X6_250)
    board = cv.aruco.CharucoBoard(board_size, 0.04, 0.02, aruco_dict)
    detector = cv.aruco.CharucoDetector(board)
    
    # 打开摄像头
    cap = cv.VideoCapture(camera_id)
    
    print("快速检测开始 - 按ESC退出")
    
    while True:
        ret, frame = cap.read()
        if not ret:
            break
            
        # 检测
        corners, ids, marker_corners, marker_ids = detector.detectBoard(frame)
        
        # 显示结果
        display = frame.copy()
        if ids is not None:
            cv.aruco.drawDetectedCornersCharuco(display, corners, ids)
            cv.putText(display, f"检测到 {len(ids)} 个角点", (10, 30), 
                      cv.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        
        cv.imshow('Charuco快速检测', display)
        
        if cv.waitKey(1) == 27:
            break
    
    cap.release()
    cv.destroyAllWindows()

if __name__ == "__main__":
    quick_charuco_test()