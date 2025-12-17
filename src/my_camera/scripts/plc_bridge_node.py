#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import threading
import rospy
from std_msgs.msg import Bool
import snap7
from snap7.util import set_bool

class PLCBoxBridge:
    def __init__(self):
        rospy.init_node("plc_box_bridge")

        # ---- PLC params ----
        self.plc_ip   = rospy.get_param("~plc_ip", "192.168.0.1")
        self.plc_rack = int(rospy.get_param("~rack", 0))
        self.plc_slot = int(rospy.get_param("~slot", 1))

        # DB{db_num}.DBX{db_byte}.{db_bit}
        self.db_num  = int(rospy.get_param("~db_num", 21))
        self.db_byte = int(rospy.get_param("~db_byte", 0))
        self.db_bit  = int(rospy.get_param("~db_bit", 0))

        # ---- Anti spam / industrial ----
        self.only_on_change = bool(rospy.get_param("~only_on_change", True))
        self.write_rate_hz  = float(rospy.get_param("~write_rate_hz", 10.0))  # giới hạn max ghi/giây
        self.safe_reset_on_shutdown = bool(rospy.get_param("~safe_reset_on_shutdown", True))
        self.shutdown_value = bool(rospy.get_param("~shutdown_value", False))

        # reconnect backoff
        self.reconnect_base = float(rospy.get_param("~reconnect_base_sec", 1.0))
        self.reconnect_max  = float(rospy.get_param("~reconnect_max_sec", 10.0))
        self._backoff = self.reconnect_base
        self._next_reconnect_t = 0.0

        # ---- State ----
        self._lock = threading.Lock()
        self._desired_state = None      # state mới nhất từ ROS
        self._last_sent_state = None    # state đã gửi PLC gần nhất

        # ---- PLC client ----
        self.plc = snap7.client.Client()

        # ---- ROS IO ----
        self.sub = rospy.Subscriber("/box_detector/is_box", Bool, self.cb_is_box, queue_size=1)

        period = 1.0 / max(1.0, self.write_rate_hz)
        self.timer = rospy.Timer(rospy.Duration(period), self.on_timer)

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("PLCBoxBridge started. PLC=%s rack=%d slot=%d -> DB%d.DBX%d.%d | rate=%.1fHz | only_on_change=%s",
                      self.plc_ip, self.plc_rack, self.plc_slot,
                      self.db_num, self.db_byte, self.db_bit,
                      self.write_rate_hz, self.only_on_change)

    def _is_connected(self):
        try:
            return bool(self.plc.get_connected())
        except Exception:
            return False

    def _disconnect(self):
        try:
            self.plc.disconnect()
        except Exception:
            pass

    def _ensure_connected(self):
        if self._is_connected():
            return True

        now = time.monotonic()
        if now < self._next_reconnect_t:
            return False

        try:
            rospy.logwarn_throttle(2.0, "PLC not connected. Connecting to %s...", self.plc_ip)
            self.plc.connect(self.plc_ip, self.plc_rack, self.plc_slot)
            if self._is_connected():
                rospy.loginfo("Connected to PLC.")
                # force resend after reconnect
                with self._lock:
                    self._last_sent_state = None
                self._backoff = self.reconnect_base
                return True
        except Exception as e:
            rospy.logwarn_throttle(2.0, "PLC connect failed: %s", e)

        self._next_reconnect_t = now + self._backoff
        self._backoff = min(self.reconnect_max, self._backoff * 2.0)
        return False

    def _write_dbx_bool(self, value: bool):
        if not self._ensure_connected():
            return False

        try:
            data = self.plc.db_read(self.db_num, self.db_byte, 1)
            set_bool(data, 0, self.db_bit, bool(value))
            self.plc.db_write(self.db_num, self.db_byte, data)

            rospy.loginfo_throttle(1.0, "PLC WRITE: DB%d.DBX%d.%d = %d",
                                   self.db_num, self.db_byte, self.db_bit, int(value))
            return True

        except Exception as e:
            rospy.logwarn_throttle(1.0, "PLC write failed: %s (disconnect)", e)
            self._disconnect()
            with self._lock:
                self._last_sent_state = None
            return False

    def cb_is_box(self, msg: Bool):
        # KHÔNG ghi PLC trong callback (tránh block)
        state = bool(msg.data)
        with self._lock:
            self._desired_state = state

    def on_timer(self, _evt):
        with self._lock:
            desired = self._desired_state
            last_sent = self._last_sent_state

        if desired is None:
            return

        if self.only_on_change and (last_sent is not None) and (desired == last_sent):
            return

        ok = self._write_dbx_bool(desired)
        if ok:
            with self._lock:
                self._last_sent_state = desired

    def on_shutdown(self):
        if self.safe_reset_on_shutdown:
            rospy.logwarn("Shutdown -> write safe value %s to PLC", self.shutdown_value)
            try:
                self._write_dbx_bool(self.shutdown_value)
            except Exception:
                pass
        self._disconnect()

    def spin(self):
        rospy.spin()

if __name__ == "__main__":
    try:
        PLCBoxBridge().spin()
    except rospy.ROSInterruptException:
        pass
