#!/usr/bin/env python3

import rospy
import random
import math
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion
# Make sure your package name in the next two lines is correct
from final_project.srv import DetermineSettings
from final_project.msg import AwardLocations

class CoordinateNavigator:
    def __init__(self):
        rospy.init_node('coordinate_navigator', anonymous=True)

        # Get parameters (from launch file)
        self.unit_id = rospy.get_param('~robot_id')
        self.primary_name = rospy.get_param('~robot_name')
        self.secondary_name = rospy.get_param('~second_robot_name')
        self.limit_val = rospy.get_param('~award_limit')
        self.radius_const = rospy.get_param('/R')

        # --- Define ROS Topic Names ---
        # Publisher Topics
        self.cmd_vel_topic = f'/{self.primary_name}/cmd_vel'
        self.award_pub_topic = f'/{self.primary_name}/award_locations'
        
        # Subscriber Topics (Own robot's data)
        self.laser_sub_topic = f'/{self.primary_name}/base_scan'
        self.odom_sub_topic = f'/{self.primary_name}/base_pose_ground_truth'
        
        # Subscriber Topics (Other robot's data)
        self.peer_award_sub_topic = f'/{self.secondary_name}/award_locations'
        self.peer_odom_sub_topic = f'/{self.secondary_name}/base_pose_ground_truth' 
        
        # --- ROS Publishers and Subscribers ---
        self.vel_publisher = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=10)
        self.trophy_loc_pub = rospy.Publisher(self.award_pub_topic, AwardLocations, queue_size=1, latch=True)
        rospy.Subscriber(self.laser_sub_topic, LaserScan, self._laser_readout)
        rospy.Subscriber(self.odom_sub_topic, Odometry, self.update_pose)
        rospy.Subscriber(self.peer_award_sub_topic, AwardLocations, self._peer_trophy_report)

        # For Robot 2: listen for the other robot's initial position
        if self.unit_id == 2:
            self.peer_odom_sub = rospy.Subscriber(self.peer_odom_sub_topic, Odometry, self._peer_odom_acquisition)

        # --- State Variables ---
        self.pose = None
        self.current_heading = 0.0
        self.sensor_readings = None
        self.initial_coords = None
        self.peer_initial_coords = None
        self.peer_coords_obtained = False

        # --- Motion Control Variables ---
        self.speed_fwd = 0.0
        self.speed_rot = 0.0
        self.trophy_count = 0
        self.found_trophies = []

        # --- State Machine and Rotation Direction ---
        self.proc_stage = 0  # 0: INITIALIZING
        self.rotation_direction = -1 if self.unit_id == 1 else 1 # Robot 1 starts left, Robot 2 starts right
        self.target_orientation = 0.0
        self.side_movement_origin = None
        self.wait_start_time = 0.0 # For wait duration
        self.wait_duration = 2.0 # Wait duration (seconds)
        
        # --- Award and Cell Information ---
        self.grid_points = self._generate_grid_points()
        # Destination cell ID for each robot
        self.destination_grid_id = 24 if self.unit_id == 1 else 10

        rospy.loginfo(f"[{self.primary_name}] CoordinateNavigator (ID: {self.unit_id}) initialized.")

    def _laser_readout(self, msg):
        self.sensor_readings = msg

    def update_pose(self, data):
        self.pose = data.pose.pose
        orientation_q = self.pose.orientation
        _, _, self.current_heading = euler_from_quaternion([
            orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        
        # Record robot's initial position
        if not self.initial_coords:
            self.initial_coords = self.pose.position

    def _peer_odom_acquisition(self, msg):
        if not self.peer_coords_obtained:
            self.peer_initial_coords = msg.pose.pose.position
            self.peer_coords_obtained = True
            rospy.loginfo(f"[{self.primary_name}] Received {self.secondary_name}'s initial position: (x={self.peer_initial_coords.x:.2f}, y={self.peer_initial_coords.y:.2f})")
            # Unregister subscription after initial position is obtained
            self.peer_odom_sub.unregister()

    def _peer_trophy_report(self, msg):
        rospy.loginfo(f"[{self.primary_name}] Received award locations from {self.secondary_name}:")
        for i, loc in enumerate(msg.locations):
            # Also find and log the cell ID for incoming awards if desired.
            # This would require a reverse lookup or re-calculating the closest cell.
            # For brevity, we'll just log the coordinates as they are sent.
            rospy.loginfo(f"    - Award {i+1}: (x={loc.x:.2f}, y={loc.y:.2f})")

    def _generate_grid_points(self):
        points = {}
        # Grid 6x6, each cell 3.16x3.16, total size 19x19
        interval = 19.0 / 6.0
        # Adjust starting coordinates as the map is centered at (0,0)
        start_coord = -19.0 / 2.0 + interval / 2.0
        x_coords = [start_coord + i * interval for i in range(6)]
        y_coords = [start_coord + i * interval for i in range(6)]
        cell_index = 1
        # Cell IDs start from bottom-left and proceed row by row.
        for y_val in y_coords:
            for x_val in x_coords:
                points[cell_index] = Point(x=x_val, y=y_val, z=0)
                cell_index += 1
        return points

    def _get_active_grid_id(self):
        if not self.pose:
            return None
        min_distance_sq = float('inf')
        active_id = None
        for c_id, pt_val in self.grid_points.items():
            d_sq = (self.pose.position.x - pt_val.x)**2 + \
                   (self.pose.position.y - pt_val.y)**2
            if d_sq < min_distance_sq:
                min_distance_sq = d_sq
                active_id = c_id
        # Return ID only if close enough to the cell center
        return active_id if math.sqrt(min_distance_sq) < 0.5 else None

    def _select_trophy_spots(self):
        if self.trophy_count > 0:
            all_cell_ids = list(self.grid_points.keys())
            selected_ids = random.sample(all_cell_ids, self.trophy_count)
            self.found_trophies = [self.grid_points[c_id] for c_id in selected_ids]
            
            rospy.loginfo(f"[{self.primary_name}] Awards assigned to the following cells (ID, x, y):")
            for c_id in selected_ids: # Iterate through selected_ids to get both ID and coords
                trophy_point = self.grid_points[c_id]
                rospy.loginfo(f"    - Cell ID: {c_id}, Coords: (x={trophy_point.x:.2f}, y={trophy_point.y:.2f})")

    def _normalize_angle(self, angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi

    def _get_nearest_axis_angle(self, angle):
        candidates = [0, math.pi/2, math.pi, -math.pi/2, -math.pi] 
        
        closest_angle = 0
        min_diff = float('inf')

        for cardinal in candidates:
            diff = abs(self._normalize_angle(angle - cardinal))
            if diff < min_diff:
                min_diff = diff
                closest_angle = cardinal
        
        # For consistency, return pi instead of -pi
        if closest_angle == -math.pi:
            return math.pi
            
        return closest_angle

    def _halt_movement(self):
        """Stops the robot."""
        self.vel_publisher.publish(Twist())

    def _query_system_settings(self):
        rospy.loginfo(f"[{self.primary_name}] Waiting for service /determine_settings...")
        rospy.wait_for_service('/determine_settings')
        try:
            service_proxy = rospy.ServiceProxy('/determine_settings', DetermineSettings)
            response = service_proxy(self.unit_id, self.limit_val)
            self.speed_fwd = response.NavigationSetting.speed.linear.x
            self.speed_rot = response.NavigationSetting.speed.angular.z
            self.trophy_count = response.NavigationSetting.num_awards
            rospy.loginfo(f"[{self.primary_name}] Settings received: Linear Speed={self.speed_fwd:.2f}, Angular Speed={self.speed_rot:.2f}, Award Count={self.trophy_count}")
            self._select_trophy_spots()
            return True
        except rospy.ServiceException as e:
            rospy.logerr(f"[{self.primary_name}] Service call failed: {e}")
            return False

    # movetogoal2.py's euclidean_distance function
    def euclidean_distance(self, goal_pose): 
        if not self.pose:
            return float('inf')
        dx_sq = (goal_pose.x - self.pose.position.x)**2
        dy_sq = (goal_pose.y - self.pose.position.y)**2
        return math.sqrt(dx_sq + dy_sq)

    # movetogoal2.py's steering_angle function
    def steering_angle(self, goal_pose):
        """Calculates the required angle from the current position to the goal point."""
        if not self.pose:
            return 0.0
        delta_x = goal_pose.x - self.pose.position.x
        delta_y = goal_pose.y - self.pose.position.y
        return math.atan2(delta_y, delta_x)

    # movetogoal2.py's linear_vel function
    def linear_vel(self, goal_pose, constant=0.1): # constant is kept for consistency but speed comes from service
        """Calculates linear velocity based on distance to the target point."""
        distance = self.euclidean_distance(goal_pose)
        # Uses our own speed_fwd, but can be adjusted for a 'slowing down' effect like in movetogoal2.py
        return min(self.speed_fwd, distance * constant) # For a PID-like effect

    # movetogoal2.py's angular_vel function
    def angular_vel(self, goal_pose, constant=0.5): # constant is kept for consistency but speed comes from service
        """Calculates angular velocity based on angular difference to the target point."""
        required_angle = self.steering_angle(goal_pose)
        angle_difference = self._normalize_angle(required_angle - self.current_heading)
        # Simple direction control based on angular_diff
        return self.speed_rot * (1 if angle_difference > 0 else -1)

    def execute_navigation(self):
        """Executes the robot's main navigation loop (State Machine)."""
        operation_rate = rospy.Rate(10) # 10 Hz

        previous_cell = -1

        while not rospy.is_shutdown():
            # Check if necessary data is available
            if not self.pose or not self.sensor_readings:
                operation_rate.sleep()
                continue

            # Check current cell ID in each loop
            current_cell_id = self._get_active_grid_id()
            if current_cell_id is not None and current_cell_id != previous_cell:
                rospy.loginfo(f"[{self.primary_name}] Now in cell {current_cell_id}")
                previous_cell = current_cell_id

            # --- STATE MACHINE ---
            if self.proc_stage == 0: # 'INITIALIZING'
                rospy.loginfo(f"[{self.primary_name}] Initializing and requesting settings...")
                if self._query_system_settings():
                    # Robot 2 waits until Robot 1's initial position is obtained
                    if self.unit_id == 2:
                        while not self.peer_coords_obtained and not rospy.is_shutdown():
                            rospy.loginfo_throttle(2, f"[{self.primary_name}] Waiting for {self.secondary_name}'s initial position...")
                            operation_rate.sleep()
                    self.proc_stage = 1 # 'TURNING_TO_INITIAL'
                    # Set target to turn North (pi/2) initially
                    self.target_orientation = math.pi / 2
                    # No need for a verbose log here, "Initializing" covers it.

                else:
                    rospy.logerr(f"[{self.primary_name}] Failed to get settings. Shutting down.")
                    rospy.signal_shutdown("System configuration failed")

            elif self.proc_stage == 1: # 'TURNING_TO_INITIAL'
                angle_delta = self._normalize_angle(self.target_orientation - self.current_heading)
                if abs(angle_delta) > 0.02: # Tolerance (~1 degree)
                    move_command = Twist()
                    move_command.angular.z = self.speed_rot * (1 if angle_delta > 0 else -1)
                    self.vel_publisher.publish(move_command)
                else:
                    self._halt_movement()
                    rospy.sleep(0.5) # Short pause
                    self.proc_stage = 2 # 'MOVING_UP'
                    # No verbose log needed here, as cell updates cover movement status

            elif self.proc_stage in [2, 3]: # 'MOVING_UP' or 'MOVING_DOWN'
                # Check if destination cell is reached
                if current_cell_id == self.destination_grid_id:
                    self._halt_movement()
                    self.wait_start_time = rospy.get_time() # Start wait timer
                    self.proc_stage = 9 # 'WAITING_AT_CELL_CENTER'
                    rospy.loginfo(f"[{self.primary_name}] Reached destination cell {current_cell_id}. Waiting for {self.wait_duration} seconds.")
                    continue # Immediately proceed to waiting

                # Use a 60-degree arc (30 degrees left, 30 degrees right) for front laser data
                num_ranges = len(self.sensor_readings.ranges)
                center_index = num_ranges // 2
                arc_width_indices = 30 # Approximately 30 degrees to the left and right

                # Keep range within valid bounds
                start_index = max(0, center_index - arc_width_indices)
                end_index = min(num_ranges, center_index + arc_width_indices)
                
                front_arc_ranges = self.sensor_readings.ranges[start_index:end_index]
                
                # Filter out 'inf' or 'nan' values
                valid_ranges = [r for r in front_arc_ranges if math.isfinite(r)]

                # Stop if no valid data
                if not valid_ranges:
                    rospy.logwarn_throttle(1, f"[{self.primary_name}] No valid front laser readings, stopping.")
                    self._halt_movement()
                    operation_rate.sleep()
                    continue

                min_front_dist = min(valid_ranges)

                if min_front_dist > 0.8: # If no obstacle or far away, move forward
                    move_command = Twist()
                    move_command.linear.x = self.speed_fwd
                    self.vel_publisher.publish(move_command)
                else: # If obstacle, stop and transition to turning
                    self._halt_movement()
                    self.proc_stage = 7 # 'TURNING' (generic turn state)
                    # Find nearest cardinal axis angle and turn 90 degrees
                    axis_angle = self._get_nearest_axis_angle(self.current_heading)
                    self.target_orientation = self._normalize_angle(axis_angle + self.rotation_direction * math.pi/2)
                    rospy.loginfo(f"[{self.primary_name}] Wall detected. Turning.")

            elif self.proc_stage == 7: # 'TURNING' (generic turn state)
                angle_delta = self._normalize_angle(self.target_orientation - self.current_heading)
                if abs(angle_delta) > 0.02: # Tolerance
                    move_command = Twist()
                    move_command.angular.z = self.speed_rot * (1 if angle_delta > 0 else -1)
                    self.vel_publisher.publish(move_command)
                else:
                    self._halt_movement()
                    rospy.sleep(0.2) # Short pause

                    if self.side_movement_origin: # If turning after sideways movement
                        self.side_movement_origin = None # Reset sideways movement origin
                        # Transition to next vertical movement stage based on robot's orientation
                        if abs(self._normalize_angle(self.current_heading - math.pi/2)) < 0.2: # If facing North (up)
                            self.proc_stage = 2 # 'MOVING_UP'
                        else: # If facing South (down)
                            self.proc_stage = 3 # 'MOVING_DOWN'
                        self.rotation_direction *= -1 # Reverse direction for next turn
                        # No verbose log needed here
                    else: # If turning after vertical movement (to go sideways)
                        self.proc_stage = 8 # 'MOVING_SIDEWAYS'
                        self.side_movement_origin = self.pose.position
                        # No verbose log needed here

            elif self.proc_stage == 8: # 'MOVING_SIDEWAYS'
                dist_traveled = self.euclidean_distance(self.side_movement_origin)
                if dist_traveled < self.radius_const: # If R distance not covered
                    move_command = Twist()
                    move_command.linear.x = self.speed_fwd
                    self.vel_publisher.publish(move_command)
                else: # If R distance covered, stop and transition to turning
                    self._halt_movement()
                    self.proc_stage = 7 # 'TURNING' (generic turn state)
                    # Set target angle to turn up/down
                    axis_angle = self._get_nearest_axis_angle(self.current_heading)
                    self.target_orientation = self._normalize_angle(axis_angle + self.rotation_direction * math.pi/2)
                    rospy.loginfo(f"[{self.primary_name}] Sideways movement complete. Turning.")
            
            elif self.proc_stage == 9: # 'WAITING_AT_CELL_CENTER' (New state)
                if (rospy.get_time() - self.wait_start_time) < self.wait_duration:
                    rospy.loginfo_throttle(1, f"[{self.primary_name}] Waiting at cell center ({self.wait_duration - (rospy.get_time() - self.wait_start_time):.1f}s remaining).")
                    self._halt_movement() # Ensure no movement during wait
                else:
                    rospy.loginfo(f"[{self.primary_name}] Finished waiting at cell center. Pattern completed.")
                    self.proc_stage = 4 # 'COMPLETED'

            elif self.proc_stage == 4: # 'COMPLETED'
                # Publish collected award locations
                trophy_msg = AwardLocations()
                trophy_msg.locations = self.found_trophies
                self.trophy_loc_pub.publish(trophy_msg)
                
                # If Robot 2, move to Robot 1's initial position
                if self.unit_id == 2:
                    if self.peer_coords_obtained:
                        self.proc_stage = 5 # 'MOVING_TO_GOAL'
                        rospy.loginfo(f"[{self.primary_name}] Moving to {self.secondary_name}'s initial position.")
                    else:
                        rospy.logerr(f"[{self.primary_name}] Failed to get {self.secondary_name}'s initial position. Cannot move to goal.")
                        self.proc_stage = 6 # 'DONE'
                else: # If Robot 1, transition directly to 'DONE'
                    self.proc_stage = 6 # 'DONE'

            elif self.proc_stage == 5: # 'MOVING_TO_GOAL' (For Robot 2 only)
                # Convert to Point object for euclidean_distance/steering_angle
                final_destination_point = Point(x=self.peer_initial_coords.x, y=self.peer_initial_coords.y, z=0)
                
                dist_to_final = self.euclidean_distance(final_destination_point)
                angle_to_final = self.steering_angle(final_destination_point)
                angle_diff = self._normalize_angle(angle_to_final - self.current_heading)

                cmd_msg = Twist()
                if dist_to_final < 0.2: # If close enough to target
                    self._halt_movement()
                    self.proc_stage = 6 # 'DONE'
                    rospy.loginfo(f"[{self.primary_name}] Reached final destination. Operations complete.")
                elif abs(angle_diff) > 0.1: # Turn towards target
                    cmd_msg.angular.z = self.angular_vel(final_destination_point)
                    self.vel_publisher.publish(cmd_msg)
                else: # Move towards target (slow down when approaching)
                    cmd_msg.linear.x = self.linear_vel(final_destination_point)
                    self.vel_publisher.publish(cmd_msg)

            elif self.proc_stage == 6: # 'DONE'
                # Already logged "Operations complete" when reaching final destination.
                # Only keep spinning to prevent node from exiting immediately.
                rospy.spin()

            operation_rate.sleep()

if __name__ == '__main__':
    try:
        navigator = CoordinateNavigator()
        navigator.execute_navigation()
    except rospy.ROSInterruptException:
        pass
