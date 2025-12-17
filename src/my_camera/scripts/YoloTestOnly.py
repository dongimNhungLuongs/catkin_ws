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

        # -------- 1. CẤU HÌNH YOLO / INPUT --------
        self.cam_topic   = rospy.get_param("~image_topic", "/camera/rgb/image_flipped")
        self.model_path  = rospy.get_param("~model_path", "best.pt")
        self.conf_thres  = float(rospy.get_param("~conf", 0.85))
        self.target_class = rospy.get_param("~target_class", "box")
        self.min_area    = float(rospy.get_param("~min_area", 1500.0))

        # Backward compatible:
        # stable_frames cũ = stable_on_frames mặc định
        stable_frames_old = int(rospy.get_param("~stable_frames", 3))
        self.stable_on_frames  = int(rospy.get_param("~stable_on_frames", stable_frames_old))
        self.stable_off_frames = int(rospy.get_param("~stable_off_frames", 3))

        # -------- 1B. TIỀN XỬ LÝ ẢNH (CHỐNG CHÓI / NHIỄU) --------
        self.pre_enable = bool(rospy.get_param("~pre_enable", True))

        # clip vùng sáng kênh V (HSV). 255 = tắt, 235~245 thường tốt cho đèn huỳnh quang
        self.pre_v_clip = int(rospy.get_param("~pre_v_clip", 240))

        # gamma > 1.0 => tối bớt (giảm chói). 1.25~1.45 hay dùng
        self.pre_gamma = float(rospy.get_param("~pre_gamma", 1.30))

        # CLAHE (LAB) để ổn định tương phản khi ánh sáng không đều
        self.pre_clahe = bool(rospy.get_param("~pre_clahe", True))
        self.pre_clahe_clip = float(rospy.get_param("~pre_clahe_clip", 2.0))
        self.pre_clahe_grid = int(rospy.get_param("~pre_clahe_grid", 8))

        # Denoise: gaussian (nhẹ) | bilateral (đẹp nhưng nặng) | nlm (nặng nhất)
        self.pre_denoise = bool(rospy.get_param("~pre_denoise", True))
        self.pre_denoise_method = rospy.get_param("~pre_denoise_method", "gaussian").lower()

        self.pre_gauss_ksize = int(rospy.get_param("~pre_gauss_ksize", 3))

        self.pre_bilateral_d = int(rospy.get_param("~pre_bilateral_d", 5))
        self.pre_bilateral_sigma_color = int(rospy.get_param("~pre_bilateral_sigma_color", 50))
        self.pre_bilateral_sigma_space = int(rospy.get_param("~pre_bilateral_sigma_space", 50))

        self.pre_nlm_h = int(rospy.get_param("~pre_nlm_h", 7))
        self.pre_nlm_hColor = int(rospy.get_param("~pre_nlm_hColor", 7))

        # Debug: vẽ lên ảnh preprocess hay ảnh gốc
        self.debug_on_preproc = bool(rospy.get_param("~debug_on_preproc", True))

        # (tuỳ chọn) publish ảnh đã preprocess để test trong rqt
        self.pub_preprocessed = bool(rospy.get_param("~pub_preprocessed", False))
        self.preprocessed_topic = rospy.get_param("~preprocessed_topic", "/yolo/preprocessed_image")

        # Tạo LUT gamma 1 lần
        self._gamma_table = self._build_gamma_table(self.pre_gamma)

        # Tạo CLAHE 1 lần
        self._clahe = None
        if self.pre_clahe:
            self._clahe = cv2.createCLAHE(
                clipLimit=self.pre_clahe_clip,
                tileGridSize=(self.pre_clahe_grid, self.pre_clahe_grid)
            )

        rospy.loginfo(
            f"[CFG] topic={self.cam_topic} | conf={self.conf_thres} | class='{self.target_class}' | min_area={self.min_area}"
        )
        rospy.loginfo(
            f"[DEBOUNCE] ON={self.stable_on_frames} frames | OFF={self.stable_off_frames} frames"
        )
        rospy.loginfo(
            f"[PRE] enable={self.pre_enable} | v_clip={self.pre_v_clip} | gamma={self.pre_gamma} | "
            f"clahe={self.pre_clahe} | denoise={self.pre_denoise}({self.pre_denoise_method})"
        )

        # -------- 2. LOAD MODEL --------
        rospy.loginfo(f"Dang tai model YOLO: {self.model_path}")
        try:
            self.model = YOLO(self.model_path)
            rospy.loginfo("-> Tai model THANH CONG!")
        except Exception as e:
            rospy.logerr(f"LOI NGHIEM TRONG: Khong tai duoc model! {e}")
            rospy.signal_shutdown("Cannot load YOLO model")
            return

        # -------- 3. KẾT NỐI ROS --------
        self.bridge = CvBridge()
        self.sub_img = rospy.Subscriber(
            self.cam_topic, Image, self.image_callback,
            queue_size=1, buff_size=2**24
        )

        self.pub_debug  = rospy.Publisher("/yolo/debug_image", Image, queue_size=1)
        self.pub_status = rospy.Publisher("/box_detector/is_box", Bool, queue_size=1)

        self.pub_pre = None
        if self.pub_preprocessed:
            self.pub_pre = rospy.Publisher(self.preprocessed_topic, Image, queue_size=1)

        # Biến debounce hysteresis
        self._on_count = 0
        self._off_count = 0
        self._output_state = False

        rospy.loginfo(f"Dang lang nghe anh tu: {self.cam_topic}")

    # ---------------- PREPROCESS HELPERS ----------------
    def _build_gamma_table(self, gamma: float):
        g = float(gamma)
        if g <= 0.01:
            g = 1.0
        table = (np.arange(256) / 255.0) ** g * 255.0
        return table.astype(np.uint8)

    def _apply_gamma(self, img_bgr):
        if abs(self.pre_gamma - 1.0) < 1e-3:
            return img_bgr
        return cv2.LUT(img_bgr, self._gamma_table)

    def _reduce_highlight_hsv(self, img_bgr):
        # Clip kênh V để giảm vùng highlight bị chói
        if self.pre_v_clip >= 255:
            return img_bgr
        v_clip = int(np.clip(self.pre_v_clip, 0, 255))
        hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        v = np.minimum(v, v_clip).astype(np.uint8)
        hsv2 = cv2.merge((h, s, v))
        return cv2.cvtColor(hsv2, cv2.COLOR_HSV2BGR)

    def _apply_clahe_lab(self, img_bgr):
        if not self.pre_clahe or self._clahe is None:
            return img_bgr
        lab = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l2 = self._clahe.apply(l)
        lab2 = cv2.merge((l2, a, b))
        return cv2.cvtColor(lab2, cv2.COLOR_LAB2BGR)

    def _denoise(self, img_bgr):
        if not self.pre_denoise:
            return img_bgr

        method = self.pre_denoise_method

        if method == "bilateral":
            return cv2.bilateralFilter(
                img_bgr,
                d=self.pre_bilateral_d,
                sigmaColor=self.pre_bilateral_sigma_color,
                sigmaSpace=self.pre_bilateral_sigma_space
            )

        if method == "nlm":
            return cv2.fastNlMeansDenoisingColored(
                img_bgr, None,
                h=self.pre_nlm_h,
                hColor=self.pre_nlm_hColor,
                templateWindowSize=7,
                searchWindowSize=21
            )

        # default gaussian (nhẹ nhất)
        k = int(self.pre_gauss_ksize)
        if k < 3:
            k = 3
        if k % 2 == 0:
            k += 1
        return cv2.GaussianBlur(img_bgr, (k, k), 0)

    def preprocess(self, frame_bgr):
        img = frame_bgr
        img = self._reduce_highlight_hsv(img)
        img = self._apply_gamma(img)
        img = self._apply_clahe_lab(img)
        img = self._denoise(img)
        return img

    # -------------------------------------------------------
    def image_callback(self, msg):
        # ===== 1) ROS Image -> OpenCV =====
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr_throttle(2.0, f"Loi cv_bridge: {e}")
            return

        H, W = frame.shape[:2]

        # ===== 1.5) PREPROCESS =====
        frame_infer = frame
        if self.pre_enable:
            frame_infer = self.preprocess(frame)

            # publish ảnh preprocess để so sánh trong rqt
            if self.pub_pre is not None:
                try:
                    pre_msg = self.bridge.cv2_to_imgmsg(frame_infer, encoding="bgr8")
                    pre_msg.header = msg.header
                    self.pub_pre.publish(pre_msg)
                except Exception:
                    pass

        debug_frame = frame_infer.copy() if self.debug_on_preproc else frame.copy()

        # ===== 2) CHẠY YOLO =====
        try:
            results = self.model.predict(
                source=frame_infer,
                imgsz=640,
                conf=self.conf_thres,
                verbose=False
            )[0]
        except Exception:
            return

        boxes = results.boxes

        # ===== 3) TÌM BOX HỢP LỆ =====
        found_valid_box = False

        if boxes is not None and len(boxes) > 0:
            for box in boxes:
                cls_id = int(box.cls[0])
                conf   = float(box.conf[0])

                class_name = self.model.names[cls_id] if self.model.names else str(cls_id)

                # 3.1. đúng class?
                if self.target_class not in class_name:
                    continue

                # 3.2. toạ độ
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)

                x1 = max(0, min(W - 1, x1))
                x2 = max(0, min(W - 1, x2))
                y1 = max(0, min(H - 1, y1))
                y2 = max(0, min(H - 1, y2))

                area = (x2 - x1) * (y2 - y1)

                # 3.3. lọc area nhỏ
                if area < self.min_area:
                    cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 255), 1)
                    continue

                # ===> VALID BOX <===
                found_valid_box = True

                # vẽ debug
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 0), 3)

                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                cv2.drawMarker(debug_frame, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)

                label = f"{class_name} {conf*100:.0f}%"
                cv2.putText(debug_frame, label, (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                break

        # ===== 4) DEBOUNCE ON/OFF (HYSTERESIS) =====
        # ON cần stable_on_frames frame liên tiếp thấy box
        # OFF cần stable_off_frames frame liên tiếp không thấy box
        if found_valid_box:
            self._on_count += 1
            self._off_count = 0
        else:
            self._off_count += 1
            self._on_count = 0

        # chuyển sang ON
        if (not self._output_state) and (self._on_count >= self.stable_on_frames):
            self._output_state = True
            self._on_count = self.stable_on_frames

        # chuyển sang OFF
        if self._output_state and (self._off_count >= self.stable_off_frames):
            self._output_state = False
            self._off_count = self.stable_off_frames

        current_status = self._output_state

        # Publish tín hiệu Bool (cho PLC)
        self.pub_status.publish(Bool(data=current_status))

        # ===== 5) VẼ TRẠNG THÁI LÊN MÀN HÌNH =====
        if current_status:
            text_st = f"PLC SEND: 1 (DETECTED)  ON:{self._on_count}/{self.stable_on_frames}"
            color_st = (0, 255, 0)
        else:
            text_st = f"PLC SEND: 0 (NO BOX)   OFF:{self._off_count}/{self.stable_off_frames}"
            color_st = (0, 0, 255)

        cv2.rectangle(debug_frame, (0, 0), (W, 40), (50, 50, 50), -1)
        cv2.putText(debug_frame, text_st, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, color_st, 2)

        # Publish ảnh debug
        try:
            out_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
            out_msg.header = msg.header
            self.pub_debug.publish(out_msg)
        except Exception:
            pass


if __name__ == '__main__':
    try:
        node = YoloTestSimple()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
        