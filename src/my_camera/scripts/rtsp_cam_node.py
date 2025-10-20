#!/usr/bin/env python3
import os, cv2, yaml, rospy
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
    if not file_url: return info
    path = file_url.replace("file://", "", 1) if file_url.startswith("file://") else file_url
    if not os.path.isfile(path): return info
    with open(path, "r") as f:
        data = yaml.safe_load(f)
    info.width  = int(data.get("image_width", w))
    info.height = int(data.get("image_height", h))
    info.distortion_model = data.get("distortion_model", "plumb_bob")
    info.K = data.get("camera_matrix", {}).get("data", [1,0,0, 0,1,0, 0,0,1])
    info.D = data.get("distortion_coefficients", {}).get("data", [0,0,0,0,0])
    info.R = data.get("rectification_matrix", {}).get("data", [1,0,0, 0,1,0, 0,0,1])
    info.P = data.get("projection_matrix", {}).get("data", [1,0,0,0, 0,1,0,0, 0,0,1,0])
    return info

if __name__ == "__main__":
    rospy.init_node("rtsp_cam_node")
    url  = rospy.get_param("~url", "rtsp://admin:admin@192.168.1.116:8554/live")
    use_tcp = bool(rospy.get_param("~use_tcp", False))
    frame_id = rospy.get_param("~frame_id", "camera_optical_frame")
    camera_info_url = rospy.get_param("~camera_info_url", "")  # có thể bỏ trống khi chưa calib
    fps = float(rospy.get_param("~fps", 30.0))

    pipe = build_pipeline(url, use_tcp)
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        cap = cv2.VideoCapture(url)  # fallback FFmpeg
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            rospy.logerr("Cannot open RTSP: %s", url); raise SystemExit

    pub_img  = rospy.Publisher("/camera/image_raw", Image, queue_size=1)
    pub_info = rospy.Publisher("/camera/camera_info", CameraInfo, queue_size=10)
    br = CvBridge()
    rate = rospy.Rate(fps)
    cam_info_msg = None

    while not rospy.is_shutdown():
        ok, frame = cap.read()
        if not ok:
            rospy.logwarn_throttle(2.0, "No frame from RTSP"); continue

        img = br.cv2_to_imgmsg(frame, encoding="bgr8")
        img.header.stamp = rospy.Time.now()
        img.header.frame_id = frame_id
        pub_img.publish(img)

        if cam_info_msg is None:
            h, w = frame.shape[:2]
            cam_info_msg = load_camera_info(camera_info_url, w, h)
        cam_info_msg.header = img.header
        pub_info.publish(cam_info_msg)

        rate.sleep()
