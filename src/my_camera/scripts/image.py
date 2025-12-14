import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import matplotlib.pyplot as plt

# Khởi tạo ROS node
rospy.init_node('image_processing_node', anonymous=True)

# Tạo đối tượng CvBridge để chuyển đổi ROS Image messages sang OpenCV
bridge = CvBridge()


def image_callback(msg):
    try:
        # Chuyển đổi từ ROS Image message sang OpenCV image
        img = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 1. Chuyển sang ảnh xám
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # 2. Tiền xử lý: Làm mờ (Gaussian Blur)
        blurred = cv2.GaussianBlur(gray, (7, 7), 0)

        # 3. Thuật toán Canny (Dò tìm cạnh)
        edges = cv2.Canny(blurred, 30, 100)

        # 4. Tìm đường bao (Contours) từ ảnh Canny
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Tạo bản sao ảnh gốc để vẽ kết quả lên
        result_img = img.copy()
        count = 0

        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)
            cv2.rectangle(result_img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            count += 1

        cv2.imshow("Result", result_img)
        cv2.waitKey(1)

    except CvBridgeError as e:
        rospy.logerr("CvBridge error: %s", e)
    except Exception as e:
        rospy.logerr("Image processing error: %s", e)
# ...existing code...
# Subscribe and keep node alive
rospy.Subscriber("/camera/image_raw", Image, image_callback, queue_size=1)
rospy.spin()