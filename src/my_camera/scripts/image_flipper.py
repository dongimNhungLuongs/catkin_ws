#!/usr/bin/env python3
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class ImageFlipper:
    def __init__(self):
        rospy.init_node('image_flipper_node', anonymous=True)
        self.bridge = CvBridge()

        self.image_sub = rospy.Subscriber("/camera/rgb/image_raw", Image, self.callback)
        self.image_pub = rospy.Publisher("/camera/rgb/image_flipped", Image, queue_size=1)
        
        # Cập nhật log
        rospy.loginfo("Dang xu ly: Xoay anh 90 do NGUOC chieu kim dong ho...")

    def callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        # --- PHẦN XOAY ẢNH (ĐÃ SỬA) ---
        
        # [CŨ - Bị ngược] Xoay 90 độ theo chiều kim đồng hồ
        # flipped_image = cv2.rotate(cv_image, cv2.ROTATE_90_CLOCKWISE)

        # [MỚI - Chuẩn] Xoay 90 độ NGƯỢC chiều kim đồng hồ
        flipped_image = cv2.rotate(cv_image, cv2.ROTATE_90_COUNTERCLOCKWISE)
        
        # ------------------------------

        try:
            pub_msg = self.bridge.cv2_to_imgmsg(flipped_image, "bgr8")
            pub_msg.header = data.header
            self.image_pub.publish(pub_msg)
        except CvBridgeError as e:
            rospy.logerr(e)

if __name__ == '__main__':
    try:
        flipper = ImageFlipper()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass