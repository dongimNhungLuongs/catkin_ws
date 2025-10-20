#!/usr/bin/env python3
import rospy
from number_demo.srv import CheckNumber

def main():
    rospy.init_node("number_client")
    rospy.wait_for_service("check_number")  # chờ server sẵn sàng
    check_number = rospy.ServiceProxy("check_number", CheckNumber)

    while not rospy.is_shutdown():
        try:
            n = int(input("Nhập số cần kiểm tra: "))
            resp = check_number(n)
            if resp.exists:
                print(f"Số {n} CÓ trong mảng 0-9")
            else:
                print(f"Số {n} KHÔNG có trong mảng 0-9")
        except Exception as e:
            print("Lỗi:", e)

if __name__ == "__main__":
    main()

