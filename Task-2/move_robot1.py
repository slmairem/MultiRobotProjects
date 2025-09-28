#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist

if __name__ == '__main__':
    rospy.init_node('robot_mover')
    robot_name = rospy.get_param('~robot_name', 'tb3_0')
    pub = rospy.Publisher(f'/{robot_name}/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)

    move = Twist()
    move.linear.x = 0.2
    move.angular.z = 0.0

    while not rospy.is_shutdown():
        pub.publish(move)
        rate.sleep()

