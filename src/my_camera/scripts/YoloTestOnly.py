#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from ultralytics import YOLO

class YoloTestSimple:
    def __init__(self):
        rospy.init_node('yolo_test_only')
        rospy.loginfo("--- KHOI DONG CHE DO KIEM TRA YOLO (DEBUG + CENTER POINT) ---")

        # -------- 1. CẤU HÌNH --------
        # Mặc định lấy ảnh đã xoay từ hệ thống USB Camera
        self.cam_topic   = rospy.get_param("~image_topic", "/camera/rgb/image_flipped")
        self.model_path  = rospy.get_param("~model_path", "best.pt")

        # Ngưỡng tự tin (mặc định 0.85 = 85%)
        self.conf_thres  = float(rospy.get_param("~conf", 0.85))

        # Tên class mục tiêu (vd: 'box')
        self.target_class = rospy.get_param("~target_class", "box")

        # Lọc diện tích nhỏ (px^2) để tránh nhiễu (ví dụ bụi bẩn)
        self.min_area    = float(rospy.get_param("~min_area", 1500.0))

        # Số frame liên tiếp phải thấy box mới xuất True (Chống nhiễu tín hiệu PLC)
        self.stable_frames = int(rospy.get_param("~stable_frames", 3))

        # -------- 2. LOAD MODEL --------
        rospy.loginfo(f"Dang tai model YOLO: {self.model_path}")
        try:
            self.model = YOLO(self.model_path)
            rospy.loginfo("-> Tai model THANH CONG!")
        except Exception as e:
            rospy.logerr(f"LOI NGHIEM TRONG: Khong tai duoc model! {e}")
            return

        # -------- 3. KẾT NỐI ROS --------
        self.bridge = CvBridge()
        self.sub_img = rospy.Subscriber(
            self.cam_topic, Image, self.image_callback,
            queue_size=1, buff_size=2**24
        )

        self.pub_debug  = rospy.Publisher("/yolo/debug_image", Image, queue_size=1)
        self.pub_status = rospy.Publisher("/box_detector/is_box", Bool, queue_size=1)

        # Biến trạng thái
        self._stable_count = 0   # Đếm số frame liên tiếp thấy box
        self._last_output  = False

        rospy.loginfo(f"Dang lang nghe anh tu: {self.cam_topic}")

    # -------------------------------------------------------
    def image_callback(self, msg):
        # ===== 1) ROS Image -> OpenCV =====
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr_throttle(2.0, f"Loi cv_bridge: {e}")
            return

        H, W = frame.shape[:2]
        debug_frame = frame.copy()

        # ===== 2) CHẠY YOLO =====
        try:
            results = self.model.predict(
                source=frame,
                imgsz=640,
                conf=self.conf_thres,
                verbose=False
            )[0]
        except Exception as e:
            return

        boxes = results.boxes

        # ===== 3) TÌM BOX TỐT NHẤT =====
        best_box_coords = None # Tọa độ box tốt nhất
        found_valid_box = False

        if len(boxes) > 0:
            for box in boxes:
                cls_id = int(box.cls[0])
                conf   = float(box.conf[0])
                
                # Lấy tên class an toàn
                if self.model.names:
                    class_name = self.model.names[cls_id]
                else:
                    class_name = str(cls_id)

                # 3.1. Kiểm tra đúng tên Class
                if self.target_class not in class_name:
                    continue

                # 3.2. Lấy tọa độ
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                
                # Giới hạn trong khung hình
                x1 = max(0, min(W-1, x1))
                x2 = max(0, min(W-1, x2))
                y1 = max(0, min(H-1, y1))
                y2 = max(0, min(H-1, y2))

                # 3.3. Tính diện tích
                area = (x2 - x1) * (y2 - y1)
                
                # 3.4. Kiểm tra diện tích tối thiểu
                if area < self.min_area:
                    # Vẽ màu vàng cảnh báo (Quá nhỏ)
                    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 255), 1)
                    continue
                
                # ===> TÌM THẤY BOX HỢP LỆ <===
                found_valid_box = True
                best_box_coords = (x1, y1, x2, y2)
                
                # Vẽ khung XANH LÁ (OK)
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 0), 3)
                
                # Vẽ tâm (Center Point)
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                cv2.drawMarker(debug_frame, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
                
                # Vẽ text thông tin
                label = f"{class_name} {conf*100:.0f}%"
                cv2.putText(debug_frame, label, (x1, y1 - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                
                # Chỉ lấy 1 box đầu tiên (hoặc logic tốt nhất) rồi break
                break 

        # ===== 4) XỬ LÝ TÍN HIỆU ỔN ĐỊNH (DEBOUNCE) =====
        if found_valid_box:
            self._stable_count += 1
        else:
            self._stable_count = 0 # Reset ngay nếu mất dấu
        
        # Quyết định output: Chỉ gửi True nếu đã thấy liên tiếp N frame
        current_status = False
        if self._stable_count >= self.stable_frames:
            current_status = True
            # Giới hạn bộ đếm để không tràn số
            self._stable_count = self.stable_frames + 1
        
        # Publish tín hiệu Bool (cho PLC)
        self.pub_status.publish(Bool(data=current_status))

        # ===== 5) VẼ TRẠNG THÁI LÊN MÀN HÌNH =====
        if current_status:
            text_st = "PLC SEND: 1 (DETECTED)"
            color_st = (0, 255, 0) # Xanh
        else:
            text_st = f"PLC SEND: 0 (WAITING {self._stable_count}/{self.stable_frames})"
            color_st = (0, 0, 255) # Đỏ

        # Vẽ thanh header
        cv2.rectangle(debug_frame, (0, 0), (W, 40), (50, 50, 50), -1)
        cv2.putText(debug_frame, text_st, (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, color_st, 2)

        # Publish ảnh debug
        try:
            out_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
            self.pub_debug.publish(out_msg)
        except Exception as e:
            pass

if __name__ == '__main__':
    try:
        node = YoloTestSimple()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass