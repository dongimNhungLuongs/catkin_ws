#!/usr/bin/env python3
import rospy
from std_msgs.msg import Int32

def callback(msg):
    rospy.loginfo(f"[Subscriber] Nhận số: {msg.data}")

def main():
    rospy.init_node("number_sub")
    rospy.Subscriber("number_topic", Int32, callback)
    rospy.spin()  # giữ node chạy mãi

if __name__ == "__main__":
    main()

