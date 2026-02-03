from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    robot = LaunchConfiguration("robot")
    ee = LaunchConfiguration("ee")
    scene_yaml = LaunchConfiguration("scene_yaml")
    ops_config = LaunchConfiguration("config")
    task = LaunchConfiguration("task")

    cell_desc = FindPackageShare("cell_description")
    bringup = FindPackageShare("cell_bringup")
    moveit_cfg = FindPackageShare("cell_moveit_config")

    control_launch = PathJoinSubstitution([bringup, "launch", "bringup_cell_control.launch.py"])
    urdf_xacro = PathJoinSubstitution([cell_desc, "urdf", "cells", "cell.xacro"])
    srdf_xacro = PathJoinSubstitution([moveit_cfg, "config", "srdf", "cell.srdf.xacro"])

    robot_description = Command([
        "xacro ", urdf_xacro,
        " robot:=", robot,
        " ee:=", ee,
        " robot_tool_link:=lbr_link_ee"
    ])

    robot_description_semantic = Command([
        "xacro ", srdf_xacro,
        " robot:=", robot,
        " ee:=", ee
    ])
    
    robot_description_param = ParameterValue(robot_description, value_type=str)
    robot_description_semantic_param = ParameterValue(robot_description_semantic, value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="iiwa7"),
        DeclareLaunchArgument("ee", default_value="robotiq_2f85"),
        DeclareLaunchArgument(
            "scene_yaml",
            default_value=PathJoinSubstitution([FindPackageShare("cell_scene_cpp"), "config", "scene.yaml"]),
            description="Path to scene YAML for cell_scene_cpp",
        ),
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([FindPackageShare("cell_ops_cpp"), "config", "tasks.yaml"]),
            description="Path to tasks/config YAML for cell_ops_cpp",
        ),
        DeclareLaunchArgument("task", default_value="pick_place", description="Task name for cell_ops_cpp"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(control_launch),
            launch_arguments={"robot": robot, "ee": ee}.items(),
        ),

        Node(
            package="cell_scene_cpp",
            executable="scene_loader_node",
            output="screen",
            parameters=[{"scene_yaml": scene_yaml}],
        ),

        Node(
            package="cell_ops_cpp",
            executable="cell_ops_node",
            output="screen",
            parameters=[{"config": ops_config, "task": task}],
        ),

        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                {"robot_description": robot_description_param},
                {"robot_description_semantic": robot_description_semantic_param},
                {"publish_robot_description": True},
                {"publish_robot_description_semantic": True},                
                PathJoinSubstitution([moveit_cfg, "config", "kinematics", "iiwa7.yaml"]),
                PathJoinSubstitution([moveit_cfg, "config", "planning_pipelines", "ompl_planning.yaml"]),
                PathJoinSubstitution([moveit_cfg, "config", "controllers", "moveit_controllers.yaml"]),
            ],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            parameters=[
                {"robot_description": robot_description_param},
                {"robot_description_semantic": robot_description_semantic_param},
                PathJoinSubstitution([moveit_cfg, "config", "kinematics", "iiwa7.yaml"]),
            ],
            arguments=["-d", PathJoinSubstitution([bringup, "rviz", "cell_layout.rviz"])],
        ),
    ])
