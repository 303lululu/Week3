#!/usr/bin/env python3
import rospy
from beginner_tutorials.srv import AddTwoInts, AddTwoIntsResponse

def handle_add_two_ints(req):
    print("收到请求: a=%s, b=%s" % (req.a, req.b))
    return AddTwoIntsResponse(req.a + req.b)

def add_two_ints_server():
    rospy.init_node('add_two_ints_server')
    s = rospy.Service('add_two_int', AddTwoInts, handle_add_two_ints)
    print("服务端已启动，等待客户端请求...")
    rospy.spin()

if __name__ == "__main__":
    add_two_ints_server()
