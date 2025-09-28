#!/usr/bin/env python3
import rospy
import tf
from geometry_msgs.msg import Twist
import math

def follow_loop(listener, follower, leader):
    pub = rospy.Publisher(f'/{follower}/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)

    SAFE_DISTANCE = 0.4  # minimum güvenli takip mesafesi

    while not rospy.is_shutdown():
        try:
            listener.waitForTransform(f"/{follower}", f"/{leader}", rospy.Time(0), rospy.Duration(1.0))
            (trans, rot) = listener.lookupTransform(f"/{follower}", f"/{leader}", rospy.Time(0))

            distance = math.sqrt(trans[0] ** 2 + trans[1] ** 2)

            vel_msg = Twist()
            if distance > SAFE_DISTANCE:
                vel_msg.linear.x = 0.5 * distance
            else:
                vel_msg.linear.x = 0.0  # çok yakınsa ilerleme

            vel_msg.angular.z = 4.0 * math.atan2(trans[1], trans[0])
            pub.publish(vel_msg)

        except (tf.Exception, tf.ConnectivityException, tf.LookupException):
            continue

        rate.sleep()

if __name__ == '__main__':
    rospy.init_node('robot_tf_listener')
    follower = rospy.get_param('~follower')
    leader = rospy.get_param('~leader')
    listener = tf.TransformListener()
    follow_loop(listener, follower, leader)

