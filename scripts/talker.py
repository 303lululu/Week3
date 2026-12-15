#!/usr/bin/env python3
import rospy
from std_msgs.msg import String

def talker():
    # 创建一个 Publisher，发布名为 'chatter' 的话题，消息类型为 String，队列长度为 10
    pub = rospy.Publisher('chatter', String, queue_size=10)
    # 初始化 ROS 节点，命名为 'talker'，anonymous=True 确保节点名唯一
    rospy.init_node('talker', anonymous=True)
    # 设置循环频率为 10Hz (每秒发送 10 次)
    rate = rospy.Rate(10) 
    
    while not rospy.is_shutdown():
        # 拼接要发送的字符串
        hello_str = "hello world %s" % rospy.get_time()
        # 在终端打印日志信息
        rospy.loginfo(hello_str)
        # 将消息发布出去
        pub.publish(hello_str)
        # 按照设定的频率休眠
        rate.sleep()

if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
