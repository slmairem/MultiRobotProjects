## Project Overview
This project implements **multi-robot navigation and coordination** in ROS Stage/Gazebo environments.  
It covers obstacle-aware motion planning, inter-robot communication, service-based parameter configuration, and TF-based following behaviors.

---

## Task-1 – Multi-Robot Motion & Communication

### A. Motion Planning
- **Starting positions:**
  - Robot-1 → (x = -7.5, y = -7.5)
  - Robot-2 → (x = 7.5, y = -7.5)
- Both robots initially face **upward**.
- Motion rules:
  - Move upward until detecting a wall/obstacle (via sensors).
  - Turn left/right, then move along **x-axis** for a fixed distance `R` (defined in `params.yaml`).
  - Up/Down motion is **controlled by sensors**, not fixed distance.
- Pattern continues until reaching the **goal cell**.
- After finishing:
  - **Robot-2 moves to Robot-1’s initial location** using `movetogoal2.py`.  
  - Initial positions are **not hardcoded** → obtained by subscribing to `odom` or `base_pose_ground_truth`.

---

### B. Service: Award Settings & Velocity
- **Custom Message:** `RobotMsg`
  - `Twist` → linear & angular velocity
  - `Int64` → number of awards
- **Custom Service:** `DetermineSettings`
  - **Request:**  
    - `robotId (Int64)`  
    - `awardLimit (Int64)`  
  - **Response:**  
    - `NavigationSetting (RobotMsg)` → velocity + award count
- Rules:
  - Robot-1 → linear = 0.2, angular = 0.2, awardLimit = 4
  - Robot-2 → linear = 0.3, angular = 0.3, awardLimit = 3
- Each robot randomly assigns awards to **cell IDs** in its path.

---

### C. Robot Communication
- After completing their motion:
  - Each robot sends **award coordinates (x, y)** to the other robot.
  - The receiving robot **prints** the received list in the terminal.

---

## Task-2 – Multi-Robot TF Following
Extension of `turtle_tf_broadcaster.py` & `turtle_tf_listener.py`.

- Robot-2 follows Robot-1.  
- Robot-3 follows Robot-2.  

### Cases:
1. **Case-1:**  
   - Robot-1 moves with fixed linear & angular velocity.  
   - Robots 2 & 3 follow accordingly.  

2. **Case-2:**  
   - Robot-1 runs `CornerFollower.py`.  
   - Tested in `turtlebot3_world.launch`.  

---

## Key Features
- Obstacle-aware motion planning using sensors  
- YAML-based parameter configuration (`R` value)  
- Custom ROS messages & services  
- Inter-robot communication for award sharing  
- TF-based multi-robot following chain  

---
