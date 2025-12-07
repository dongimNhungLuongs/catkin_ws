#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MayQuetKeyence.py (phiên bản dễ hiểu của sr600_client.py)

Node ROS1 này kết nối với máy quét Keyence SR-600 qua module N-L1 (TCP).
Kiến trúc này sửj dụng 3 luồng (thread) để đảm bảo hệ thống không bao giờ bị "tắc":
1. Luồng chính (ROS): Chỉ nhận lệnh và chạy callback.
2. Luồng Quản lý Kết nối: Một luồng riêng chỉ có nhiệm vụ kết nối và tự động kết nối lại.
3. Luồng Đọc Dữ liệu: Một luồng riêng chỉ có nhiệm vụ lắng nghe dữ liệu từ máy quét.
"""
import rospy
import socket
import threading  # Thư viện để chạy đa luồng
import re
import time
from std_msgs.msg import String, Empty, Bool
from std_srvs.srv import Trigger, TriggerResponse

# --- Các hàm trợ giúp (Helper) ---

def giai_ma_chuoi_tho(s):
    """Hàm này chuyển chuỗi "\\r\\n" thành ký tự Enter thật."""
    return s.replace("\\r", "\r").replace("\\n", "\n").replace("\\t", "\t")

def chuyen_hex_sang_bytes(chuoi_hex):
    """Hàm này chuyển chuỗi "54 52 47 0D" thành dạng bytes."""
    import re
    danh_sach_hex = re.findall(r"[0-9A-Fa-f]{2}", chuoi_hex)
    return bytes(int(x, 16) for x in danh_sach_hex)

# --- Lớp (Class) chính của Node ---

class MayQuetKeyence(object):
    def __init__(self):
        rospy.loginfo("--- Khởi động Node Máy Quét Keyence ---")
        
        # -------- 1. Lấy các tham số từ file launch --------
        self.ip_may_quet = rospy.get_param("~host", "192.168.0.50")
        self.port_may_quet = int(rospy.get_param("~port", 9004))
        
        self.thoi_gian_cho_ket_noi = float(rospy.get_param("~connect_timeout", 3.0))
        self.thoi_gian_cho_doc_du_lieu = float(rospy.get_param("~read_timeout", 1.0))
        self.tu_dong_ket_noi_lai = bool(rospy.get_param("~auto_reconnect", True))

        # Ký tự báo hiệu kết thúc một gói tin (ví dụ: \r\n)
        self.ky_tu_ket_thuc = giai_ma_chuoi_tho(rospy.get_param("~result_terminator", "\\r\\n"))
        
        # Mẫu Regex để trích xuất mã vạch (mặc định lấy tất cả)
        self.khuon_mau_trich_xuat = rospy.get_param("~result_regex", r"^(.*)$")
        self.regex = re.compile(self.khuon_mau_trich_xuat)

        # Lệnh quét
        self.lenh_quet_ascii = rospy.get_param("~trigger_cmd_ascii", "")
        self.lenh_quet_hex = rospy.get_param("~trigger_cmd_hex", "")
        self.hau_to_lenh_quet = giai_ma_chuoi_tho(rospy.get_param("~trigger_suffix", ""))

        # -------- 2. Khởi tạo ROS Publishers/Subscribers --------
        # Nơi publish mã vạch đã được trích xuất
        self.pub_ma_vach = rospy.Publisher("~code", String, queue_size=10)
        # Nơi publish dữ liệu thô (để debug)
        self.pub_du_lieu_tho = rospy.Publisher("~raw", String, queue_size=10)
        
        # Các cách để kích hoạt máy quét
        self.sub_trigger_rong = rospy.Subscriber("~trigger", Empty, self.khi_co_lenh_quet_rong, queue_size=10)
        self.sub_trigger_bool = rospy.Subscriber("~trigger_bool", Bool, self.khi_co_lenh_quet_bool, queue_size=10)
        self.dich_vu_quet_mot_lan = rospy.Service("~trigger_once", Trigger, self.xu_ly_dich_vu_quet)

        # -------- 3. Khởi tạo trạng thái Socket và Đa luồng --------
        
        # Đây là biến lưu trữ kết nối TCP (socket)
        self.ket_noi_tcp = None 
        
        # Đây là một "cái khóa" để bảo vệ biến self.ket_noi_tcp.
        # Giống như chìa khóa phòng: luồng nào giữ chìa khóa thì mới được
        # phép truy cập vào self.ket_noi_tcp để tránh xung đột.
        self.khoa_ket_noi = threading.Lock() 
        
        # Buffer (bộ đệm) để lưu trữ dữ liệu thô nhận về
        self.bo_dem_du_lieu_tho = "" 
        
        # Cờ để báo cho các luồng con dừng lại khi tắt node
        self.co_dung_luong = threading.Event() 

        # -------- 4. Khởi động các luồng (Thread) --------
        
        # Luồng 1: Chuyên quản lý kết nối (tự động kết nối lại)
        self.luong_quan_ly_ket_noi = threading.Thread(target=self.vong_lap_quan_ly_ket_noi, daemon=True)
        self.luong_quan_ly_ket_noi.start()

        # Luồng 2: Chuyên đọc dữ liệu từ máy quét
        self.luong_doc_du_lieu = threading.Thread(target=self.vong_lap_doc_du_lieu, daemon=True)
        self.luong_doc_du_lieu.start()

        rospy.loginfo("MayQuetKeyence: Đã kết nối với %s:%d ...", self.ip_may_quet, self.port_may_quet)

    # ---- Các hàm xử lý lệnh quét (Trigger) ----
    
    def khi_co_lenh_quet_rong(self, _msg):
        """Callback khi nhận topic Empty"""
        self.gui_lenh_quet()

    def khi_co_lenh_quet_bool(self, msg):
        """Callback khi nhận topic Bool"""
        if msg.data: # Chỉ quét khi là True
            self.gui_lenh_quet()

    def xu_ly_dich_vu_quet(self, _req):
        """Callback khi nhận gọi Service"""
        thanh_cong = self.gui_lenh_quet()
        tin_nhan = "Đã gửi lệnh" if thanh_cong else "Gửi lệnh thất bại (chưa kết nối)"
        return TriggerResponse(success=thanh_cong, message=tin_nhan)

    def tao_lenh_quet_bytes(self):
        """Hàm này xây dựng lệnh quét (dạng bytes) từ tham số"""
        payload = b"" # Chuỗi bytes rỗng
        if self.lenh_quet_ascii:
            payload = self.lenh_quet_ascii.encode("ascii", errors="ignore")
        elif self.lenh_quet_hex:
            payload = chuyen_hex_sang_bytes(self.lenh_quet_hex)
        
        if self.hau_to_lenh_quet:
            payload += self.hau_to_lenh_quet.encode("latin1")
        return payload

    def gui_lenh_quet(self):
        """Hàm chính để gửi lệnh quét qua TCP/IP"""
        
        lenh_can_gui = self.tao_lenh_quet_bytes()
        
        if not lenh_can_gui:
            rospy.logwarn("MayQuetKeyence: Lệnh quét rỗng. Hãy kiểm tra param ~trigger_cmd_ascii hoặc ~trigger_cmd_hex.")
            return False
            
        # Yêu cầu "chìa khóa" (Lock) trước khi truy cập socket
        with self.khoa_ket_noi: 
            if self.ket_noi_tcp is None:
                rospy.logwarn("MayQuetKeyence: Không thể gửi lệnh (chưa có kết nối).")
                return False
            try:
                self.ket_noi_tcp.sendall(lenh_can_gui)
                rospy.loginfo("MayQuetKeyence: Đã gửi lệnh quét (%d bytes).", len(lenh_can_gui))
                return True
            except Exception as e:
                rospy.logwarn("MayQuetKeyence: Gửi lệnh thất bại: %s", e)
                return False

    # ---- Các hàm chạy trên Luồng riêng (Threads) ----

    def mo_ket_noi_moi(self):
        """Hàm nội bộ để mở một socket TCP mới"""
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(self.thoi_gian_cho_ket_noi)
        s.connect((self.ip_may_quet, self.port_may_quet))
        s.settimeout(self.thoi_gian_cho_doc_du_lieu) # Đặt timeout cho việc đọc
        return s

    def vong_lap_quan_ly_ket_noi(self):
        """
        Đây là một LUỒNG RIÊNG (Thread 1)
        Nhiệm vụ: Liên tục kiểm tra xem có đang kết nối không.
        Nếu không, nó sẽ cố gắng kết nối lại.
        """
        while not rospy.is_shutdown() and not self.co_dung_luong.is_set():
            # Yêu cầu "chìa khóa" (Lock)
            with self.khoa_ket_noi: 
                da_ket_noi = self.ket_noi_tcp is not None
            
            if not da_ket_noi and self.tu_dong_ket_noi_lai:
                try:
                    ket_noi_moi = self.mo_ket_noi_moi()
                    # Kết nối thành công, yêu cầu "chìa khóa" để gán
                    with self.khoa_ket_noi:
                        self.ket_noi_tcp = ket_noi_moi
                    rospy.loginfo("MayQuetKeyence: Đã kết nối lại thành công %s:%d", self.ip_may_quet, self.port_may_quet)
                except Exception as e:
                    rospy.logwarn_throttle(5.0, "MayQuetKeyence: Lỗi kết nối: %s", e)
                    time.sleep(1.0) # Chờ 1 giây trước khi thử lại
            
            time.sleep(0.2) # Kiểm tra lại sau 0.2 giây

    def vong_lap_doc_du_lieu(self):
        """
        Đây là một LUỒNG RIÊNG (Thread 2)
        Nhiệm vụ: Liên tục lắng nghe dữ liệu từ máy quét.
        Nó sẽ tích lũy dữ liệu vào 'bo_dem_du_lieu_tho' và xử lý.
        """
        ky_tu_ket_thuc = self.ky_tu_ket_thuc
        
        while not rospy.is_shutdown() and not self.co_dung_luong.is_set():
            # Lấy kết nối socket
            with self.khoa_ket_noi:
                s = self.ket_noi_tcp
            
            if s is None:
                time.sleep(0.1) # Chưa kết nối, ngủ 0.1s
                continue
                
            try:
                # 1. Chờ và nhận dữ liệu (lên đến 4096 bytes)
                du_lieu_tho_bytes = s.recv(4096)
                
                # 2. Nếu không nhận được gì (socket bị đóng)
                if not du_lieu_tho_bytes:
                    rospy.logwarn("MayQuetKeyence: Kết nối bị đóng (nhận được 0 bytes).")
                    with self.khoa_ket_noi:
                        try: s.close()
                        except: pass
                        self.ket_noi_tcp = None # Đặt lại là None để luồng kia kết nối lại
                    continue
                
                # 3. Tích lũy dữ liệu vào bộ đệm
                try:
                    txt = du_lieu_tho_bytes.decode("latin1")
                except Exception:
                    txt = du_lieu_tho_bytes.decode("utf-8", errors="ignore")
                
                self.bo_dem_du_lieu_tho += txt
                
                # 4. Xử lý bộ đệm, tách chuỗi bằng ký tự kết thúc
                while True:
                    if ky_tu_ket_thuc:
                        vi_tri_tach = self.bo_dem_du_lieu_tho.find(ky_tu_ket_thuc)
                        if vi_tri_tach == -1:
                            break # Chưa có đủ 1 gói tin, chờ lần recv tiếp theo
                        
                        # Đã tìm thấy 1 gói tin hoàn chỉnh
                        mot_dong_du_lieu = self.bo_dem_du_lieu_tho[:vi_tri_tach]
                        # Cập nhật lại bộ đệm (bỏ phần đã xử lý)
                        self.bo_dem_du_lieu_tho = self.bo_dem_du_lieu_tho[vi_tri_tach + len(ky_tu_ket_thuc):]
                    else:
                        # (Không có ký tự kết thúc, xử lý cả cục - không khuyến khích)
                        mot_dong_du_lieu = self.bo_dem_du_lieu_tho
                        self.bo_dem_du_lieu_tho = ""
                    
                    if mot_dong_du_lieu:
                        # 5. Publish dữ liệu thô (để debug)
                        self.pub_du_lieu_tho.publish(String(data=mot_dong_du_lieu))
                        
                        # 6. Trích xuất mã vạch bằng Regex
                        match = self.regex.match(mot_dong_du_lieu.strip())
                        if match:
                            ma_vach = match.group(1) # Lấy nhóm 1
                            self.pub_ma_vach.publish(String(data=ma_vach))
                            rospy.loginfo("MayQuetKeyence: Mã vạch = '%s'", ma_vach)

            except socket.timeout:
                # Hết giờ chờ (không có dữ liệu) -> đây là việc BÌNH THƯỜNG
                continue 
            except Exception as e:
                rospy.logwarn("MayQuetKeyence: Lỗi đọc dữ liệu: %s", e)
                with self.khoa_ket_noi:
                    try: s.close()
                    except: pass
                    self.ket_noi_tcp = None # Đặt lại để kết nối lại
                time.sleep(0.2)

    def tat_node(self):
        """Hàm này được gọi khi tắt node (Ctrl+C)"""
        rospy.loginfo("MayQuetKeyence: Đang tắt...")
        self.co_dung_luong.set() # Báo cho các luồng con dừng lại
        with self.khoa_ket_noi:
            if self.ket_noi_tcp:
                try: self.ket_noi_tcp.close()
                except: pass
                self.ket_noi_tcp = None

# --- Hàm Main để chạy Node ---

def main():
    rospy.init_node("may_quet_keyence_node")
    node = MayQuetKeyence()
    rospy.on_shutdown(node.tat_node) # Đăng ký hàm tat_node để gọi khi tắt
    rospy.spin() # Giữ node chính chạy (chờ callback)

if __name__ == "__main__":
    main()