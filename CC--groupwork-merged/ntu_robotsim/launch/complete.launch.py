"""
Main navigation launch file for ntu_robotsim .

This launch file coordinates:
- Gazebo simulation
- Robot spawning and ROS2 bridges
- RViz visualisation
"""

import launch
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """Generate the complete navigation launch description."""

    # Get package directories
    pkg_dir = get_package_share_directory('ntu_robotsim')
    pkg_dirocto = get_package_share_directory('octomap_server2')
    pkg_dirodom = get_package_share_directory('odom_to_tf_ros2')
    pkg_dirtrac = get_package_share_directory('tracker_monitor')
    pkg_navigation = get_package_share_directory('navigation')
    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )


    # Include Gazebo maze world launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir,'launch', 'cwmaze.launch.py')
        )
    )

    # Include robot spawning and bridges launch
    robot_spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'single_robot_sim.launch.py')
        )
    )

    odmetry_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dirodom, 'launch', 'atlas_odom_to_tf.launch.py')
        )
    )
    #---octomap server ----COULD IMPROVE TO REMOVE FLOOR---
    octomap_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dirocto, 'launch', 'octomap_server_launch.py')
        )
    )
     
    #from the navigation package
    nav_tools_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'nav.launch.py')
        )
    )

    # RViz 
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'include','rviz.launch.py')
        )
    )

    #teleop 
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'include','teleop.launch.py')
        )
    )
    #yolo 
    yolo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'include','customyolo.launch.py')
        )
    )
    #counter + landmark stuff
    logging = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dirtrac, 'launch','tracker.launch.py')
        )
    )

    visual_odometry = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'include', 'visual_odometry.launch.py')
        )
    )


    return LaunchDescription([
        # Launch arguments
        use_sim_time_arg,

        # Simulation environment
        gazebo_launch,
        robot_spawn_launch,

        odmetry_launch,
        #octomap_launch,
	#visual_odometry,	


        # Navigation components
        nav_tools_launch,
	teleop,

        # Visualisation
        rviz_launch,
	
	#tracking stuff
	yolo,
	logging
    ])