#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Bool
import snap7
from snap7.util import set_bool
from snap7.snap7types import Areas # type: ignore

class PLCBoxBridge:
    def __init__(self):
        rospy.init_node("plc_box_bridge")

        # ---- Tham số ROS ----
        self.plc_ip   = rospy.get_param("~plc_ip",   "192.168.0.10")
        self.plc_rack = int(rospy.get_param("~rack", 0))  # S7-1200 thường rack=0
        self.plc_slot = int(rospy.get_param("~slot", 1))  # slot CPU, thường =1

        # Ghi vào DB1.DBX0.0: byte_index=0, bit_index=0
        self.db_num      = int(rospy.get_param("~db_num", 1))
        self.db_byte     = int(rospy.get_param("~db_byte", 0))
        self.db_bit      = int(rospy.get_param("~db_bit", 0))

        # Nếu muốn chỉ gửi khi trạng thái thay đổi
        self.only_on_change = bool(rospy.get_param("~only_on_change", True))

        self.last_state = None

        # ---- Kết nối PLC ----
        self.plc = snap7.client.Client()
        self.connect_plc()

        # ---- Sub ROS ----
        self.sub = rospy.Subscriber(
            "/box_detector/is_box", Bool, self.cb_is_box,
            queue_size=1
        )

        rospy.loginfo("PLCBoxBridge started. PLC=%s rack=%d slot=%d DB%d.DBX%d.%d",
                      self.plc_ip, self.plc_rack, self.plc_slot,
                      self.db_num, self.db_byte, self.db_bit)

    # Kết nối PLC (có retry)
    def connect_plc(self):
        while not rospy.is_shutdown():
            try:
                if not self.plc.get_connected():
                    rospy.loginfo("Connecting to PLC %s...", self.plc_ip)
                    self.plc.connect(self.plc_ip, self.plc_rack, self.plc_slot)
                    if self.plc.get_connected():
                        rospy.loginfo("Connected to PLC.")
                break
            except Exception as e:
                rospy.logwarn("PLC connect failed: %s", e)
                rospy.sleep(2.0)

    def write_scan_req(self, value: bool):
        """ Ghi giá trị bool vào DB1.DBX0.0 (hoặc theo param) """
        try:
            if not self.plc.get_connected():
                self.connect_plc()

            # đọc 1 byte hiện tại
            data = self.plc.db_read(self.db_num, self.db_byte, 1)
            # set bit
            set_bool(data, 0, self.db_bit, value)
            # ghi lại
            self.plc.db_write(self.db_num, self.db_byte, data)

            rospy.loginfo_throttle(1.0,
                "Ghi PLC: DB%d.DBX%d.%d = %d",
                self.db_num, self.db_byte, self.db_bit, int(value))

        except Exception as e:
            rospy.logwarn("Loi ghi PLC: %s", e)
            try:
                self.plc.disconnect()
            except Exception:
                pass

    def cb_is_box(self, msg: Bool):
        state = bool(msg.data)

        if self.only_on_change and (self.last_state is not None) and (state == self.last_state):
            # không thay đổi, khỏi ghi
            return

        self.last_state = state
        self.write_scan_req(state)

    def spin(self):
        rospy.spin()
        # tắt PLC khi node kết thúc 
        try:
            self.plc.disconnect()
        except Exception:
            pass

if __name__ == "__main__":
    try:
        node = PLCBoxBridge()
        node.spin()
    except rospy.ROSInterruptException:
        pass
