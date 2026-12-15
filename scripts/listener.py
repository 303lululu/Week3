#!/usr/bin/env python3
import rospy
from std_msgs.msg import String

# 回调函数：每当收到消息时，就会执行这个函数
def callback(data):
    # 在终端打印收到的信息
    rospy.loginfo(rospy.get_caller_id() + "I heard %s", data.data)
    
def listener():
    # 初始化 ROS 节点，命名为 'listener'
    rospy.init_node('listener', anonymous=True)
    # 创建一个 Subscriber，订阅 'chatter' 话题，收到消息就调用 callback 函数
    rospy.Subscriber("chatter", String, callback)
    # 让程序保持运行，直到节点被关闭
    rospy.spin()

if __name__ == '__main__':
    listener()
