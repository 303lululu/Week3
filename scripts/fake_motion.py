#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import tf

rospy.init_node('fake_motion')
pub_cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
pub_odom = rospy.Publisher('/odom', Odometry, queue_size=10)
tf_broadcaster = tf.TransformBroadcaster()

rate = rospy.Rate(10)
x, y, th = 0.0, 0.0, 0.0

while not rospy.is_shutdown():
    vx, vth = 0.5, 0.5
    x += vx * math.cos(th) * 0.1
    y += vx * math.sin(th) * 0.1
    th += vth * 0.1

    cmd = Twist()
    cmd.linear.x = vx
    cmd.angular.z = vth
    pub_cmd.publish(cmd)

    odom = Odometry()
    odom.header.stamp = rospy.Time.now()
    odom.header.frame_id = 'odom'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.position.x = x
    odom.pose.pose.position.y = y
    quat = tf.transformations.quaternion_from_euler(0, 0, th)
    odom.pose.pose.orientation.x = quat[0]
    odom.pose.pose.orientation.y = quat[1]
    odom.pose.pose.orientation.z = quat[2]
    odom.pose.pose.orientation.w = quat[3]
    pub_odom.publish(odom)

    tf_broadcaster.sendTransform((x, y, 0), quat, rospy.Time.now(), "base_link", "odom")

    rate.sleep()
