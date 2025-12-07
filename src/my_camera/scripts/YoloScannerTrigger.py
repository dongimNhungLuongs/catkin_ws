#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import time
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from ultralytics import YOLO

class YoloScannerTrigger:
    def __init__(self):
        rospy.init_node('yolo_scanner_trigger')
        rospy.loginfo("--- KHOI DONG YOLO SCANNER TRIGGER (2D ONLY) ---")

        # -------- 1. CẤU HÌNH (PARAMS) --------
        # Topic ảnh đầu vào (từ camera)
        self.cam_topic = rospy.get_param("~image_topic", "/camera/image_raw")
        
        # Đường dẫn model YOLO
        self.model_path = rospy.get_param("~model_path", "best.pt")
        
        # Ngưỡng tự tin để nhận diện (0.0 - 1.0)
        self.conf_thres = float(rospy.get_param("~conf", 0.6))
        
        # Tên class cần phát hiện (ví dụ: "box")
        self.target_class = rospy.get_param("~target_class", "box")
        
        # Thời gian nghỉ giữa 2 lần kích hoạt quét (giây)
        self.cooldown_s = float(rospy.get_param("~cooldown_s", 3.0))

        # Tên Service của máy quét SR-600 (từ node sr600_client.py)
        self.trigger_service_name = rospy.get_param("~trigger_service", "/may_quet_keyence_node/trigger_once")

        # -------- 2. KHỞI TẠO YOLO --------
        rospy.loginfo(f"Dang tai model: {self.model_path}")
        try:
            self.model = YOLO(self.model_path)
            rospy.loginfo("-> Tai model THANH CONG!")
        except Exception as e:
            rospy.logerr(f"Loi tai model: {e}")
            return

        # Tìm ID của class mục tiêu (ví dụ: 'box' là ID bao nhiêu?)
        self.target_id = None
        for k, v in self.model.names.items():
            if v == self.target_class:
                self.target_id = int(k)
                break
        
        if self.target_id is None:
            rospy.logwarn(f"Canh bao: Khong tim thay class '{self.target_class}' trong model. Se nhan dien tat ca moi thu!")

        # -------- 3. ROS KẾT NỐI --------
        self.bridge = CvBridge()
        
        # Subscriber: Nhận ảnh
        self.sub_img = rospy.Subscriber(self.cam_topic, Image, self.image_callback, queue_size=1, buff_size=2**24)
        
        # Publisher: Gửi ảnh Debug ra rqt_image_view
        self.pub_debug = rospy.Publisher("/yolo/debug_image", Image, queue_size=1)

        # Service Client: Để gọi máy quét
        self.trigger_proxy = None
        try:
            rospy.loginfo(f"Dang cho service: {self.trigger_service_name} ...")
            rospy.wait_for_service(self.trigger_service_name, timeout=5.0)
            self.trigger_proxy = rospy.ServiceProxy(self.trigger_service_name, Trigger)
            rospy.loginfo("-> Da ket noi Service may quet!")
        except Exception as e:
            rospy.logwarn(f"Khong ket noi duoc Service may quet: {e}. Chi chay nhan dien anh.")

        # Biến lưu thời gian lần quét cuối
        self.last_trigger_time = 0.0

    def call_trigger_service(self):
        """Hàm gọi máy quét SR-600"""
        if self.trigger_proxy is None:
            return False
        
        try:
            # Gọi service trigger
            response = self.trigger_proxy()
            if response.success:
                rospy.loginfo(">> KICH HOAT QUET THANH CONG! <<")
                return True
            else:
                rospy.logwarn(f"Goi quet that bai: {response.message}")
                return False
        except Exception as e:
            rospy.logerr(f"Loi khi goi service: {e}")
            return False

    def image_callback(self, msg):
        """Hàm xử lý ảnh chính"""
        # 1. Chuyển đổi ảnh ROS -> OpenCV
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logwarn(f"cv_bridge error: {e}")
            return

        # 2. Chạy nhận diện YOLO
        # verbose=False để không in log rác
        results = self.model.predict(source=frame, imgsz=640, conf=self.conf_thres, verbose=False)[0]
        boxes = results.boxes

        found_target = False
        debug_frame = frame.copy()
        
        # Lấy thời gian hiện tại
        now = time.time()
        is_cooldown = (now - self.last_trigger_time) < self.cooldown_s

        # 3. Duyệt qua các vật thể tìm thấy
        if boxes is not None:
            for box in boxes:
                cls_id = int(box.cls[0])
                
                # Kiểm tra xem có phải class 'box' mình cần không
                # (Hoặc nhận tất cả nếu không tìm thấy ID lúc đầu)
                if self.target_id is None or cls_id == self.target_id:
                    found_target = True
                    
                    # Lấy tọa độ để vẽ
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                    
                    # Logic vẽ màu
                    if is_cooldown:
                        # Đang chờ (Cooldown) -> Vẽ màu Vàng
                        color = (0, 255, 255) 
                        status_text = f"WAITing... ({int(self.cooldown_s - (now - self.last_trigger_time))}s)"
                    else:
                        # Sẵn sàng -> Vẽ màu Xanh Lá
                        color = (0, 255, 0)
                        status_text = "DETECTED -> SCANNING!"

                    # Vẽ khung và chữ
                    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), color, 3)
                    cv2.putText(debug_frame, status_text, (x1, y1 - 10), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

                    # 4. KÍCH HOẠT MÁY QUÉT (Chỉ làm 1 lần cho vật thể to nhất/đầu tiên)
                    if not is_cooldown:
                        success = self.call_trigger_service()
                        if success:
                            self.last_trigger_time = now
                            # Vẽ hiệu ứng đã quét ngay lập tức
                            cv2.putText(debug_frame, "TRIGGER SENT", (x1, y1 - 30), 
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 3)
                        break # Chỉ trigger 1 lần mỗi khung hình

        # 5. Publish ảnh Debug để xem trên rqt_image_view
        try:
            out_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
            self.pub_debug.publish(out_msg)
        except Exception:
            pass

if __name__ == '__main__':
    try:
        node = YoloScannerTrigger()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass