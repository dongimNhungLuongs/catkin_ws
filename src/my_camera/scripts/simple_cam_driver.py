#!/usr/bin/env python3
import rospy
import cv2
import yaml
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

def read_calibration_file(yaml_file):
    # Hàm đọc file calibration .yaml
    with open(yaml_file, "r") as f:
        calib_data = yaml.safe_load(f)
    camera_info_msg = CameraInfo()
    camera_info_msg.width = calib_data["image_width"]
    camera_info_msg.height = calib_data["image_height"]
    camera_info_msg.K = calib_data["camera_matrix"]["data"]
    camera_info_msg.D = calib_data["distortion_coefficients"]["data"]
    camera_info_msg.R = calib_data["rectification_matrix"]["data"]
    camera_info_msg.P = calib_data["projection_matrix"]["data"]
    camera_info_msg.distortion_model = calib_data["distortion_model"]
    return camera_info_msg

def main():
    rospy.init_node('python_cam_driver', anonymous=True)
    
    # --- CẤU HÌNH ---
    topic_name = "/camera/rgb/image_raw"
    device_id = 2  # DroidCam là số 2
    fps = 30
    # Đường dẫn tuyệt đối đến file calib (Bạn sửa lại user name cho đúng nếu cần)
    calib_file = "/home/robotic/catkin_ws/src/my_camera/config/camera_info.yaml"
    # ----------------
    
    pub_img = rospy.Publisher(topic_name, Image, queue_size=1)
    pub_info = rospy.Publisher("/camera/rgb/camera_info", CameraInfo, queue_size=1)
    
    bridge = CvBridge()
    cap = cv2.VideoCapture(device_id)
    
    # Force độ phân giải 640x480
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    if not cap.isOpened():
        rospy.logerr("KHONG THE MO CAMERA SO %s", device_id)
        return

    # Load file calibration
    try:
        cam_info = read_calibration_file(calib_file)
        rospy.loginfo("Da load file Calibration thanh cong!")
    except Exception as e:
        rospy.logwarn("Khong doc duoc file Calib: %s", str(e))
        cam_info = CameraInfo() # Dùng info rỗng nếu lỗi

    rate = rospy.Rate(fps)
    
    rospy.loginfo("Camera Driver Python da khoi dong. Dang phat anh...")

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        
        if ret:
            # Chuyển ảnh sang ROS Message
            msg = bridge.cv2_to_imgmsg(frame, "bgr8")
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "camera_optical_frame"
            
            # Gửi ảnh
            pub_img.publish(msg)
            
            # Gửi thông tin calibration
            cam_info.header = msg.header
            pub_info.publish(cam_info)
        else:
            rospy.logwarn("Khong doc duoc frame tu DroidCam!")
            
        rate.sleep()

    cap.release()

if __name__ == '__main__':
    main()