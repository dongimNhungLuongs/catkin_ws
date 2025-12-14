#!/usr/bin/env python3
import os
import cv2
import yaml
import rospy
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo

def build_pipeline(url: str, use_tcp: bool) -> str:
    proto = 'tcp' if use_tcp else 'udp'
    return (f"rtspsrc location={url} latency=0 protocols={proto} ! "
            "rtph264depay ! h264parse ! avdec_h264 ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink drop=true max-buffers=1 sync=false")

def load_camera_info(file_url: str, w: int, h: int) -> CameraInfo:
    info = CameraInfo()
    info.width, info.height = w, h
    info.distortion_model = "plumb_bob"
    info.K = [1,0,0, 0,1,0, 0,0,1]
    info.D = [0,0,0,0,0]
    info.R = [1,0,0, 0,1,0, 0,0,1]
    info.P = [1,0,0,0, 0,1,0,0, 0,0,1,0]

    if not file_url:
        return info

    path = file_url.replace("file://", "", 1) if file_url.startswith("file://") else file_url
    
    if not os.path.isfile(path):
        rospy.logwarn(f"Calibration file not found: {path}")
        return info

    try:
        with open(path, "r") as f:
            data = yaml.safe_load(f)
        info.width  = int(data.get("image_width", w))
        info.height = int(data.get("image_height", h))
        info.distortion_model = data.get("distortion_model", "plumb_bob")
        info.K = data.get("camera_matrix", {}).get("data", info.K)
        info.D = data.get("distortion_coefficients", {}).get("data", info.D)
        info.R = data.get("rectification_matrix", {}).get("data", info.R)
        info.P = data.get("projection_matrix", {}).get("data", info.P)
        rospy.loginfo(f"Loaded calibration from: {path}")
    except Exception as e:
        rospy.logerr(f"Failed to parse calibration: {e}")

    return info

if __name__ == "__main__":
    rospy.init_node("rtsp_cam_node")

    url  = rospy.get_param("~url", "rtsp://admin:admin@192.168.88.107:8554/live")
    use_tcp = bool(rospy.get_param("~use_tcp", False))
    frame_id = rospy.get_param("~frame_id", "camera_optical_frame")
    camera_info_url = rospy.get_param("~camera_info_url", "") 
    fps = float(rospy.get_param("~fps", 30.0))
    
    # --- THAM SỐ MỚI: LẬT ẢNH ---
    # 2: Không lật (Mặc định)
    # 1: Lật Ngang (Dùng cho Cam trước bị ngược như gương)
    # 0: Lật Dọc (Dùng khi điện thoại quay ngược xuống đất)
    # -1: Lật cả hai (Xoay 180 độ)
    flip_code = int(rospy.get_param("~flip_code", 2))

    pipe = build_pipeline(url, use_tcp)
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    
    if not cap.isOpened():
        cap = cv2.VideoCapture(url)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            rospy.logerr(f"Cannot open RTSP: {url}")
            raise SystemExit

    pub_img  = rospy.Publisher("/camera/image_raw", Image, queue_size=1)
    pub_info = rospy.Publisher("/camera/camera_info", CameraInfo, queue_size=10)
    
    br = CvBridge()
    rate = rospy.Rate(fps)
    cam_info_msg = None

    rospy.loginfo(f"Camera started. Flip Code: {flip_code}")

    while not rospy.is_shutdown():
        ok, frame = cap.read()
        if not ok:
            rospy.logwarn_throttle(5.0, "No frame from RTSP")
            continue

        # --- XỬ LÝ LẬT ẢNH ---
        if flip_code in [0, 1, -1]:
            frame = cv2.flip(frame, flip_code)

        now = rospy.Time.now()

        img_msg = br.cv2_to_imgmsg(frame, encoding="bgr8")
        img_msg.header.stamp = now
        img_msg.header.frame_id = frame_id
        
        if cam_info_msg is None:
            h, w = frame.shape[:2]
            cam_info_msg = load_camera_info(camera_info_url, w, h)
        
        cam_info_msg.header = img_msg.header

        pub_img.publish(img_msg)
        pub_info.publish(cam_info_msg)
        rate.sleep()