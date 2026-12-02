#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("warehouse_bot")
    world_file = os.path.join(pkg_share, "worlds", "warehouse.sdf")
    urdf_file = os.path.join(pkg_share, "urdf", "my_robot.urdf")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-name", "warehouse_robot", "-topic", "robot_description",
                   "-x", "-7", "-y", "0", "-z", "0.15"],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry",
            "/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan",
            "/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V",
            "/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model",
            "/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock",
            "/model/dynamic_obstacle_1/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/model/dynamic_obstacle_2/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/model/dynamic_obstacle_3/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
        ],
        remappings=[
            ("/model/dynamic_obstacle_1/cmd_vel", "/dynamic_obstacle_1/cmd_vel"),
            ("/model/dynamic_obstacle_2/cmd_vel", "/dynamic_obstacle_2/cmd_vel"),
            ("/model/dynamic_obstacle_3/cmd_vel", "/dynamic_obstacle_3/cmd_vel"),
        ],
    )

    dynamic_obstacles_mover = Node(
        package="warehouse_bot",
        executable="dynamic_obstacles_mover",
        output="screen",
    )

    return LaunchDescription([gazebo, robot_state_publisher, spawn_robot, bridge, dynamic_obstacles_mover])

