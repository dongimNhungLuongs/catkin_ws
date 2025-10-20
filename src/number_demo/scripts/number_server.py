#!/usr/bin/env python3
import rospy
from number_demo.srv import CheckNumber, CheckNumberResponse

# Mảng 10 số tự nhiên đầu tiên
NUMBERS = list(range(10))

def handle_check(req):
    rospy.loginfo(f"[Server] Nhận yêu cầu kiểm tra số: {req.number}")
    exists = req.number in NUMBERS
    return CheckNumberResponse(exists)

def main():
    rospy.init_node("number_server")
    service = rospy.Service("check_number", CheckNumber, handle_check)
    rospy.loginfo("Service 'check_number' sẵn sàng.")
    rospy.spin()

if __name__ == "__main__":
    main()

