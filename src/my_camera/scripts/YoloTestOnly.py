#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from ultralytics import YOLO

class YoloBoxDetectorHighPrecision:
    def __init__(self):
        rospy.init_node('yolo_box_detector')
        rospy.loginfo("--- KHOI DONG NODE NHAN DIEN BOX (HIGH PRECISION > 85%) ---")

        # -------- 1. CẤU HÌNH (ĐÃ SỬA) --------
        # Sửa mặc định thành topic đã xoay của hệ thống mới
        self.cam_topic = rospy.get_param("~image_topic", "/camera/rgb/image_flipped")
        
        self.model_path = rospy.get_param("~model_path", "best.pt")
        self.conf_thres = float(rospy.get_param("~conf", 0.85)) 
        self.target_class_name = rospy.get_param("~target_class", "box") # Cho phép config tên class từ launch

        # -------- 2. LOAD MODEL --------
        rospy.loginfo(f"Dang tai model: {self.model_path}")
        rospy.loginfo(f"Target Class: {self.target_class_name} | Conf: {self.conf_thres}")
        
        try:
            self.model = YOLO(self.model_path)
            rospy.loginfo("-> Tai model THANH CONG!")
        except Exception as e:
            rospy.logerr(f"LOI NGHIE TRONG: Khong tai duoc model! {e}")
            return

        # -------- 3. KẾT NỐI ROS --------
        self.bridge = CvBridge()
        self.sub_img = rospy.Subscriber(self.cam_topic, Image, self.image_callback, queue_size=1, buff_size=2**24)
        self.pub_debug = rospy.Publisher("/yolo/debug_image", Image, queue_size=1)
        self.pub_status = rospy.Publisher("/box_detector/is_box", Bool, queue_size=1)
        
        rospy.loginfo(f"Dang lang nghe topic: {self.cam_topic}")

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr_throttle(5.0, f"Loi cv_bridge: {e}")
            return

        # --- CHẠY NHẬN DIỆN ---
        results = self.model.predict(source=frame, imgsz=640, conf=self.conf_thres, verbose=False)[0]
        boxes = results.boxes

        debug_frame = frame.copy()
        is_box_detected = False 
        h_img, w_img, _ = frame.shape

        if len(boxes) > 0:
            for box in boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                
                # Kiểm tra xem model có load được tên class không, nếu không thì dùng index
                if self.model.names:
                    current_name = self.model.names[cls_id]
                else:
                    current_name = str(cls_id)

                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                # Kiểm tra tên Class (Box)
                if self.target_class_name.lower() in current_name.lower(): 
                    is_box_detected = True
                    
                    # Vẽ khung XANH LÁ
                    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 0), 3)
                    cv2.drawMarker(debug_frame, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
                    
                    label = f"{current_name} {conf*100:.0f}%"
                    (w_text, h_text), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                    cv2.rectangle(debug_frame, (x1, y1 - 25), (x1 + w_text, y1), (0, 255, 0), -1)
                    cv2.putText(debug_frame, label, (x1, y1 - 5), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
                else:
                    # Vật thể lạ
                    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 255), 1)

        # --- TRẠNG THÁI ---
        if is_box_detected:
            status_text = "PLC SEND: 1 (BOX DETECTED)"
            color_status = (0, 255, 0)
        else:
            status_text = "PLC SEND: 0 (WAITING)"
            color_status = (0, 0, 255)

        cv2.rectangle(debug_frame, (0, 0), (w_img, 40), (50, 50, 50), -1)
        cv2.putText(debug_frame, status_text, (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color_status, 2)

        self.pub_status.publish(Bool(data=is_box_detected))

        try:
            out_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
            self.pub_debug.publish(out_msg)
        except Exception as e:
            pass

if __name__ == '__main__':
    try:
        node = YoloBoxDetectorHighPrecision()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass