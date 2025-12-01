import datetime
from ultralytics import YOLO
import cv2
import numpy as np

# define some constants
CONFIDENCE_THRESHOLD = 0.55
GREEN = (0, 255, 0)
WHITE = (255, 255, 255)
RED = (0, 0, 255)
BLUE = (255, 0, 0)
YELLOW = (0, 255, 255)

# 初始化摄像头
# 0 表示默认摄像头，如果有多个摄像头可以尝试1,2等
video_cap = cv2.VideoCapture(0)

# 设置摄像头分辨率（可选）
video_cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
video_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
video_cap.set(cv2.CAP_PROP_FPS, 30)

# 检查摄像头是否成功打开
if not video_cap.isOpened():
    print("错误: 无法打开摄像头")
    print("请检查：")
    print("1. 摄像头是否连接正常")
    print("2. 摄像头是否被其他程序占用")
    print("3. 尝试使用不同的摄像头索引（0, 1, 2...）")
    exit()

# 获取摄像头属性
frame_width = int(video_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
frame_height = int(video_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
fps = int(video_cap.get(cv2.CAP_PROP_FPS))

print(f"摄像头信息: {frame_width}x{frame_height}, {fps}FPS")

# 创建可调整大小的窗口
cv2.namedWindow("实时检测 - 按Q退出", cv2.WINDOW_NORMAL)
cv2.resizeWindow("实时检测 - 按Q退出", 800, 600)

# load the pre-trained YOLOv11-seg model
model = YOLO("runs/segment/train8/weights/best.pt")

frame_count = 0
print("开始实时检测...")
print("按 'Q' 键退出程序")

try:
    while True:
        frame_count += 1
        start = datetime.datetime.now()

        ret, frame = video_cap.read()

        if not ret:
            print("无法读取摄像头帧")
            break

        # 检查帧尺寸
        current_height, current_width = frame.shape[:2]
        if frame_count == 1:
            print(f"第一帧尺寸: {current_width}x{current_height}")

        # run the YOLO segmentation model on the frame
        results = model(frame)

        # 创建一个半透明的覆盖层用于显示分割掩膜
        overlay = frame.copy()

        # 检查是否有检测结果
        if len(results) > 0:
            segmentation_result = results[0]

            if segmentation_result.masks is not None:
                masks = segmentation_result.masks.data
                boxes = segmentation_result.boxes
                confidences = boxes.conf.cpu().numpy()
                class_ids = boxes.cls.cpu().numpy().astype(int)

                for i in range(len(masks)):
                    confidence = confidences[i]
                    class_id = class_ids[i]

                    if float(confidence) < CONFIDENCE_THRESHOLD:
                        continue

                    mask = masks[i].cpu().numpy()
                    mask = cv2.resize(mask, (frame.shape[1], frame.shape[0]))
                    _, binary_mask = cv2.threshold(mask, 0.5, 1, cv2.THRESH_BINARY)
                    binary_mask = binary_mask.astype(np.uint8)

                    contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                    if contours:
                        largest_contour = max(contours, key=cv2.contourArea)
                        cv2.drawContours(frame, [largest_contour], -1, GREEN, 2)

                        color = [c for c in BLUE]
                        cv2.fillPoly(overlay, [largest_contour], color)

                        rotated_rect = cv2.minAreaRect(largest_contour)
                        box_points = cv2.boxPoints(rotated_rect)
                        box_points = box_points.astype(int)

                        cv2.drawContours(frame, [box_points], 0, YELLOW, 2)

                        center_x = int(rotated_rect[0][0])
                        center_y = int(rotated_rect[0][1])

                        label = f"Class {class_id}: {confidence:.2f}"
                        cv2.putText(frame, label, (center_x - 40, center_y - 20),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, RED, 2)

                        cv2.circle(frame, (center_x, center_y), 3, RED, -1)

        # 应用半透明覆盖层
        alpha = 0.3
        cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0, frame)

        # 计算并显示FPS
        end = datetime.datetime.now()
        total = (end - start).total_seconds()
        fps_text = f"FPS: {1 / total:.2f}"
        cv2.putText(frame, fps_text, (50, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 0, 255), 8)

        # 显示帧信息
        info_text = f"Frame: {frame_count} Size: {current_width}x{current_height}"
        cv2.putText(frame, info_text, (50, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        # 显示检测状态
        status_text = "实时检测中 - 按Q退出"
        cv2.putText(frame, status_text, (50, frame_height - 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        # 显示
        cv2.imshow("实时检测 - 按Q退出", frame)

        # 按Q退出
        if cv2.waitKey(1) == ord("q"):
            print("用户终止程序")
            break

except KeyboardInterrupt:
    print("程序被用户中断")

finally:
    # 释放资源
    video_cap.release()
    cv2.destroyAllWindows()
    print("摄像头已释放，程序退出")