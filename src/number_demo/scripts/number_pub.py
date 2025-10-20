#!/usr/bin/env python3
import rospy
from std_msgs.msg import Int32   # dùng kiểu số nguyên

def main():
    rospy.init_node("number_pub")  # tên node
    pub = rospy.Publisher("number_topic", Int32, queue_size=10)
    rate = rospy.Rate(1)  # 1Hz = mỗi giây gửi 1 lần
    i = 0
    while not rospy.is_shutdown():
        msg = Int32()
        msg.data = i
        rospy.loginfo(f"[Publisher] Gửi số: {msg.data}")
        pub.publish(msg)
        i += 1
        rate.sleep()

if __name__ == "__main__":
    main()

