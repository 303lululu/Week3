#!/usr/bin/env python3
import sys
import rospy
from beginner_tutorials.srv import AddTwoInts

def add_two_ints_client(x, y):
    rospy.wait_for_service('add_two_int')
    try:
        add_two_ints = rospy.ServiceProxy('add_two_int', AddTwoInts)
        resp1 = add_two_ints(x, y)
        return resp1.sum
    except rospy.ServiceException as e:
        print("服务调用失败: %s" % e)

if __name__ == "__main__":
    if len(sys.argv) == 3:
        x = int(sys.argv[1])
        y = int(sys.argv[2])
    else:
        print("用法: add_two_int_client.py X Y")
        sys.exit(1)
    print("请求求和: %s + %s" % (x, y))
    print("结果: %s" % add_two_ints_client(x, y))
