#!/usr/bin/env python3

import rospy
import random
from final_project.srv import DetermineSettings, DetermineSettingsResponse
from final_project.msg import RobotMsg
from geometry_msgs.msg import Twist

def handle_request(req):
    rospy.loginfo(f"Settings request received for robot_id: {req.robotId} with award_limit: {req.awardLimit}")

    response = DetermineSettingsResponse()
    robot_msg = RobotMsg()
    speed = Twist()

    if req.robotId == 1:
        speed.linear.x = 0.2
        speed.angular.z = 0.2
    elif req.robotId == 2:
        speed.linear.x = 0.3
        speed.angular.z = 0.3
    else:
        speed.linear.x = 0.1
        speed.angular.z = 0.1

    try:
        num_awards = random.randint(1, req.awardLimit)
    except ValueError:
        rospy.logerr("awardLimit must be at least 1. Setting num_awards to 1.")
        num_awards = 1

    robot_msg.speed = speed
    robot_msg.num_awards = num_awards
    
    response.NavigationSetting = robot_msg
    
    rospy.loginfo(f"Settings for robot_id {req.robotId}: Speed(lin={speed.linear.x}, ang={speed.angular.z}), NumAwards={num_awards}")
    
    return response

if __name__ == '__main__':
    rospy.init_node('determine_settings_server')
    service = rospy.Service('determine_settings', DetermineSettings, handle_request)
    rospy.loginfo("Service ready.")
    rospy.spin()

