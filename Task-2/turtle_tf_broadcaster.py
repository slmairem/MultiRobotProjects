#!/usr/bin/env python3
import rospy
import tf
from nav_msgs.msg import Odometry

def handle_odom(msg, robot_name):
    br = tf.TransformBroadcaster()
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    br.sendTransform(
        (position.x, position.y, 0.0),
        (orientation.x, orientation.y, orientation.z, orientation.w),
        rospy.Time.now(),
        robot_name,
        "world"
    )

if __name__ == '__main__':
    rospy.init_node('robot_tf_broadcaster')
    robot_name = rospy.get_param('~robot_name')
    rospy.Subscriber('odom', Odometry, handle_odom, robot_name)
    rospy.spin()

