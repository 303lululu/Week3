#!/usr/bin/env python3
import rospy
import tf
from turtlesim.msg import Pose

class PoseToTF:
    def __init__(self):
        self.first_pose = None
        self.tf_broadcaster = tf.TransformBroadcaster()
        self.sub = rospy.Subscriber('/turtle1/pose', Pose, self.pose_callback)

    def pose_callback(self, msg):
        if self.first_pose is None:
            self.first_pose = msg
            
        # 以第一帧的 X、Y 作为平移原点
        dx = msg.x - self.first_pose.x
        dy = msg.y - self.first_pose.y
        
        # 当前 ROS 时间戳
        current_time = rospy.Time.now()
        
        # 乌龟的偏航角转四元数
        quaternion = tf.transformations.quaternion_from_euler(0, 0, msg.theta)
        
        # 发布 odom -> base_link
        self.tf_broadcaster.sendTransform(
            (dx, dy, 0.0),
            quaternion,
            current_time,
            "base_link",
            "odom"
        )

if __name__ == '__main__':
    rospy.init_node('pose_to_tf_node')
    rospy.loginfo("发布 odom -> base_link 动态TF...")
    p = PoseToTF()
    rospy.spin()
