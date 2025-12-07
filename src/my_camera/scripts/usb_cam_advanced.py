#!/usr/bin/env python3
import os
import cv2
import yaml
import rospy
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo

def load_camera_info(file_url: str, w: int, h: int) -> CameraInfo:
    """Hàm đọc file calibration .yaml chuẩn ROS"""
    info = CameraInfo()
    info.width, info.height = w, h
    info.distortion_model = "plumb_bob"
    # Ma trận đơn vị mặc định phòng khi không load được file
    info.K = [1,0,0, 0,1,0, 0,0,1]
    info.D = [0,0,0,0,0]
    info.R = [1,0,0, 0,1,0, 0,0,1]
    info.P = [1,0,0,0, 0,1,0,0, 0,0,1,0]

    if not file_url:
        return info

    # Xử lý đường dẫn file://
    path = file_url.replace("file://", "", 1) if file_url.startswith("file://") else file_url
    
    if not os.path.isfile(path):
        rospy.logwarn_once(f"Khong tim thay file Calibration tai: {path}. Se dung tham so mac dinh.")
        return info

    try:
        with open(path, "r") as f:
            data = yaml.safe_load(f)
        
        if data:
            # Ưu tiên lấy thông số từ file
            info.width  = int(data.get("image_width", w))
            info.height = int(data.get("image_height", h))
            info.distortion_model = data.get("distortion_model", "plumb_bob")
            info.K = data.get("camera_matrix", {}).get("data", info.K)
            info.D = data.get("distortion_coefficients", {}).get("data", info.D)
            info.R = data.get("rectification_matrix", {}).get("data", info.R)
            info.P = data.get("projection_matrix", {}).get("data", info.P)
            rospy.loginfo(f"-> Da load file Calibration: {path}")
            
    except Exception as e:
        rospy.logerr(f"Loi doc file Calibration: {e}")

    return info

if __name__ == "__main__":
    rospy.init_node("usb_cam_advanced")

    # --- CẤU HÌNH ---
    # Device ID: 0 (webcam máy), 2 (DroidCam), ...
    device_id = int(rospy.get_param("~device_id", 2))
    
    # Độ phân giải mong muốn
    width = int(rospy.get_param("~width", 640))
    height = int(rospy.get_param("~height", 480))
    fps = float(rospy.get_param("~fps", 30.0))
    
    frame_id = rospy.get_param("~frame_id", "camera_optical_frame")
    camera_info_url = rospy.get_param("~camera_info_url", "") 
    
    # [GÓC XOAY] 0, 90, -90 (270), 180
    rotation = int(rospy.get_param("~rotation", 0))

    # [LẬT ẢNH] 2: Không lật, 1: Ngang, 0: Dọc, -1: Cả hai
    flip_code = int(rospy.get_param("~flip_code", 2))
    
    # Topic đầu ra (để tên là image_flipped luôn cho YOLO dùng)
    output_topic = rospy.get_param("~topic_name", "/camera/rgb/image_flipped")

    # --- KẾT NỐI CAMERA ---
    rospy.loginfo(f"Dang mo Camera ID: {device_id}...")
    cap = cv2.VideoCapture(device_id)
    
    # Ép độ phân giải (Quan trọng cho DroidCam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)

    if not cap.isOpened():
        rospy.logerr(f"KHONG THE MO CAMERA SO {device_id}!")
        raise SystemExit

    # Publishers
    pub_img  = rospy.Publisher(output_topic, Image, queue_size=1)
    pub_info = rospy.Publisher("/camera/rgb/camera_info", CameraInfo, queue_size=1)
    
    br = CvBridge()
    rate = rospy.Rate(fps)
    cam_info_msg = None

    rospy.loginfo(f"--- CAMERA USB START OK ---")
    rospy.loginfo(f"Cau hinh: ID={device_id} | Res={width}x{height} | Rotation={rotation}")

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret:
            rospy.logwarn_throttle(5.0, "Mat tin hieu Camera... Dang thu lai...")
            continue

        # --- 1. XỬ LÝ XOAY ẢNH ---
        if rotation == 90:
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        elif rotation == -90 or rotation == 270:
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        elif rotation == 180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)

        # --- 2. XỬ LÝ LẬT ẢNH ---
        if flip_code in [0, 1, -1]:
            frame = cv2.flip(frame, flip_code)

        now = rospy.Time.now()

        try:
            img_msg = br.cv2_to_imgmsg(frame, encoding="bgr8")
            img_msg.header.stamp = now
            img_msg.header.frame_id = frame_id
            
            # Load thông số Camera (Load 1 lần duy nhất sau khi biết kích thước thật của ảnh đã xoay)
            if cam_info_msg is None:
                h_real, w_real = frame.shape[:2]
                rospy.loginfo(f"Kich thuoc anh thuc te (sau khi xoay): {w_real}x{h_real}")
                cam_info_msg = load_camera_info(camera_info_url, w_real, h_real)
            
            cam_info_msg.header = img_msg.header

            pub_img.publish(img_msg)
            pub_info.publish(cam_info_msg)
            
        except Exception as e:
            rospy.logerr_throttle(1.0, f"Loi publish: {e}")

        rate.sleep()
        
    cap.release()