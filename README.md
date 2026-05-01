# Robotic Arm ROS 2 & MoveIt Workspace

This repository contains a complete ROS 2 workspace for the simulation, kinematic planning, and control of a custom robotic arm. It integrates **ROS 2**, **Gazebo**, and **MoveIt 2** to provide a full simulation environment and C++ control interface.

## 📦 Packages Included
* **`robotic_arm_description`**: Contains the physical description of the robot. Includes the URDF/Xacro files, high-resolution 3D `.STL` meshes, and launch files to spawn the robot in Gazebo and RViz.
* **`robotic_arm_moveit_config`**: The core MoveIt 2 configuration package generated via the MoveIt Setup Assistant. Contains SRDF, joint limits, kinematics configurations, and standard MoveIt launch files.
* **`robotic_arm_moveit`**: Additional custom MoveIt configurations, including Pilz industrial motion planner limits and specific controller setups.
* **`robotic_arm_app`**: A custom C++ application package containing nodes (like `moveit_interface.cpp`) to programmatically control the arm using the MoveIt MoveGroup API.

## 🛠️ Prerequisites
Before building, ensure you have the following installed on your Ubuntu system:
* ROS 2 (Humble or later recommended)
* MoveIt 2
* Gazebo Simulator
* `colcon` build tools and `rosdep`

## 🚀 Build Instructions
1. **Clone the repository:** `git clone https://github.com/Albakatoshy/Robotic-Arm-ROS2-MoveIt.git` and `cd Robotic-Arm-ROS2-MoveIt`
2. **Install dependencies:** `source /opt/ros/humble/setup.bash` then `rosdep install --from-paths src --ignore-src -r -y`
3. **Build the workspace:** `colcon build --symlink-install`
4. **Source the workspace:** `source install/setup.bash`

## 🎮 Usage Examples
*Note: Ensure you have sourced your workspace in every new terminal before running these commands.*
* **Visualize in RViz alone:** `ros2 launch robotic_arm_description display.launch.py`
* **Launch MoveIt 2 Demo:** `ros2 launch robotic_arm_moveit_config demo.launch.py`
* **Spawn in Gazebo:** `ros2 launch robotic_arm_description gazebo.launch.py`

## 🧑‍💻 Author
**Abdalrahman Ahmed Albakatoshy** (@Albakatoshy)
