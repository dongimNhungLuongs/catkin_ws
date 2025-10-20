#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

def image_callback(msg):
    bridge = CvBridge()
    # Chuyển đổi ảnh ROS sang OpenCV
    cv_image = bridge.imgmsg_to_cv2(msg, "bgr8")
    cv2.imshow("Camera Feed", cv_image)  # Hiển thị ảnh
    cv2.waitKey(1)

def main():
    rospy.init_node("camera_node")
    rospy.Subscriber("/camera/image_raw", Image, image_callback)  # Lắng nghe topic ảnh
    rospy.spin()

if __name__ == "__main__":
    main()

