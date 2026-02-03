from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    ee = LaunchConfiguration("ee")

    cell_desc = FindPackageShare("cell_description")
    bringup = FindPackageShare("cell_bringup")

    urdf_xacro = PathJoinSubstitution([cell_desc, "urdf", "cells", "cell.xacro"])
    controllers_yaml = PathJoinSubstitution([bringup, "config", "ros2_controllers.yaml"])

    robot_description = Command([
        "xacro ", urdf_xacro,
        " robot:=", robot,
        " ee:=", ee,
        " robot_tool_link:=lbr_link_ee"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="iiwa7"),
        DeclareLaunchArgument("ee", default_value="robotiq_2f85"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                {"robot_description": robot_description},
                controllers_yaml,
            ],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
            output="screen",
        ),
        
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["gripper_trajectory_controller", "--controller-manager", "/controller_manager"],
            output="screen",
        ),
    ])
