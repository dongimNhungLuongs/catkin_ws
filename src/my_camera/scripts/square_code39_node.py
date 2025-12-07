#!/usr/bin/env python3
import cv2, numpy as np, rospy, json
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pyzbar.pyzbar import decode, ZBarSymbol

# Màu sắc cho viền và nhãn
GREEN = (0, 255, 0)
RED = (0, 0, 255)

# Hàm sắp xếp 4 góc (TL, TR, BR, BL)
def order_corners(pts):
    s = pts.sum(axis=1)          # x+y
    d = np.diff(pts, axis=1)     # x-y
    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmin(d)]
    bl = pts[np.argmax(d)]
    return np.array([tl, tr, br, bl], dtype=np.float32)

# Kiểm tra xem contour có phải hình vuông hoặc chữ nhật hợp lệ không
def approx_is_rect(cnt, min_area=6000, tol_rad=np.deg2rad(20)):
    if cv2.contourArea(cnt) < min_area: return False, None
    peri = cv2.arcLength(cnt, True)
    approx = cv2.approxPolyDP(cnt, 0.02 * peri, True)
    if len(approx) != 4 or not cv2.isContourConvex(approx): return False, None
    pts = approx.reshape(-1, 2).astype(np.float32)
    v = np.roll(pts, -1, axis=0) - pts
    for i in range(4):
        a = v[i] / (np.linalg.norm(v[i]) + 1e-9)
        b = v[(i - 1) % 4] / (np.linalg.norm(v[(i - 1) % 4]) + 1e-9)
        ang = np.arccos(np.clip(np.dot(a, b), -1, 1))
        if abs(ang - np.pi / 2) > tol_rad: return False, None
    return True, approx

# Hàm warp ROI theo 4 góc của hình vuông
def warp_by_corners(img, corners, dst_w=600):
    w = int(max(np.linalg.norm(corners[1] - corners[0]),
                np.linalg.norm(corners[2] - corners[3])))
    h = int(max(np.linalg.norm(corners[3] - corners[0]),
                np.linalg.norm(corners[2] - corners[1])))
    if w < 1 or h < 1: return None
    scale = float(dst_w) / max(w, 1)
    dst_w2 = dst_w
    dst_h2 = max(int(h * scale), 200)
    dst = np.array([[0, 0], [dst_w2 - 1, 0], [dst_w2 - 1, dst_h2 - 1], [0, dst_h2 - 1]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(corners, dst)
    roi = cv2.warpPerspective(img, M, (dst_w2, dst_h2))
    return roi

# Node chính nhận diện vật thể và barcode
class SquareCode39Node:
    def __init__(self):
        self.image_topic = rospy.get_param("~image_topic", "/camera/image_rect")
        self.min_area_px = int(rospy.get_param("~min_area_px", 8000))
        self.pub_annot = rospy.Publisher("/scan/annotated", Image, queue_size=1)
        self.pub_code = rospy.Publisher("/inventory/ingest_code", String, queue_size=10)  # gửi code string cho inventory
        self.pub_det = rospy.Publisher("/scan/detections", String, queue_size=10)  # JSON: code + bbox
        self.br = CvBridge()
        rospy.Subscriber(self.image_topic, Image, self.cb, queue_size=1)

    # Hàm decode mã barcode (Code39)
    def decode_code39(self, roi):
        cand = []
        for img in [roi,
                    cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY),
                    cv2.adaptiveThreshold(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY), 255,
                                          cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 21, 5)]:
            res = decode(img, symbols=[ZBarSymbol.CODE39])
            cand.extend(res)
        if not cand: return None
        best = max(cand, key=lambda x: len(x.data or b""))
        try:
            return best.data.decode("utf-8").strip()
        except:  # fallback
            return best.data.decode(errors="ignore").strip()

    def cb(self, msg: Image):
        img = self.br.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 1.5)
        edges = cv2.Canny(gray, 60, 150)
        edges = cv2.dilate(edges, np.ones((3, 3), np.uint8), 1)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        annotated = img.copy()
        best, best_area, best_corners = None, 0, None

        # Dò tất cả các contour, tìm hình vuông/chữ nhật
        for c in contours:
            ok, approx = approx_is_rect(c, self.min_area_px)
            if not ok: continue
            a = cv2.contourArea(c)
            if a > best_area:
                best_area = a
                best = c
                best_corners = order_corners(approx.reshape(-1, 2).astype(np.float32))

        payload = None
        if best is not None and best_corners is not None:
            # Vẽ viền xanh quanh vật thể nhận diện
            cv2.polylines(annotated, [best_corners.astype(int)], True, GREEN, 3, cv2.LINE_AA)

            # Cắt ROI theo 4 góc vật thể
            roi = warp_by_corners(img, best_corners, dst_w=640)
            code = self.decode_code39(roi) if roi is not None else None

            if not code:
                # Nếu không đọc được code trong ROI, thử quét cả ảnh
                code = self.decode_code39(img)

            if code:
                # Kỳ vọng mã barcode dạng 'xx-yy-zz'
                parts = code.split('-')
                if len(parts) == 3:
                    xx, yy, zz = parts[0].strip(), parts[1].strip(), parts[2].strip()
                else:
                    xx = yy = ""; zz = code

                # Vẽ nhãn đỏ ở trên viền và ở giữa vật thể
                tl, tr, br, bl = best_corners
                top_mid = ((tl + tr) * 0.5).astype(int)
                (tw, th), _ = cv2.getTextSize(code, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
                top_org = (int(top_mid[0] - tw / 2), max(15, int(top_mid[1] - 10)))
                for off in [(2, 2), (0, 0)]:
                    cv2.putText(annotated, code, (top_org[0] + off[0], top_org[1] + off[1]),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0) if off == (2, 2) else RED, 2, cv2.LINE_AA)
                center = np.mean(best_corners, axis=0).astype(int)
                for off in [(2, 2), (0, 0)]:
                    cv2.putText(annotated, code, (center[0] - tw // 2 + off[0], center[1] + th // 2 + off[1]),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0) if off == (2, 2) else RED, 2, cv2.LINE_AA)
                cv2.circle(annotated, tuple(center), 5, RED, -1, cv2.LINE_AA)

                payload = {
                    "code": code,
                    "xx": xx, "yy": yy, "zz": zz,
                    "bbox": best_corners.astype(int).tolist(),
                    "stamp": msg.header.stamp.to_nsec()
                }
                # Publish dữ liệu barcode và bbox
                self.pub_det.publish(String(json.dumps(payload)))
                self.pub_code.publish(String(code))

        # Xuất ảnh annotate
        self.pub_annot.publish(self.br.cv2_to_imgmsg(annotated, encoding="bgr8"))

if __name__ == "__main__":
    rospy.init_node("square_code39_node")
    SquareCode39Node()
    rospy.spin()
