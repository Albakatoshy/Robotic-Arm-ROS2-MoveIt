import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import SetParameter  # <-- We added this import!

def generate_launch_description():
    gazebo_ros_pkg = FindPackageShare('gazebo_ros').find('gazebo_ros')
    moveit_config_pkg = FindPackageShare('robotic_arm_moveit_config').find('robotic_arm_moveit_config')
    
    # Force ALL nodes to use Gazebo's clock instead of your computer's clock
    sim_time_param = SetParameter(name='use_sim_time', value=True)
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py'))
    )
    
    spawn_entity = ExecuteProcess(
        cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', 
             '-topic', 'robot_description', 
             '-entity', 'robotic_arm',
             '-z', '0.2'],
        output='screen'
    )
    
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_config_pkg, 'launch', 'demo.launch.py')),
        launch_arguments={
            'use_fake_hardware': 'false',
        }.items()
    )

    return LaunchDescription([
        sim_time_param, # <-- We added this to the top of the launch sequence!
        gazebo,
        spawn_entity,
        moveit
    ])