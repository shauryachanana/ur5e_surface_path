from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    # Initialize Arguments
    ur_type = LaunchConfiguration("ur_type")
    safety_limits = LaunchConfiguration("safety_limits")
    # General arguments
    controllers_file = LaunchConfiguration("controllers_file")
    description_file = LaunchConfiguration("description_file")
    moveit_launch_file = LaunchConfiguration("moveit_launch_file")
    launch_servo = LaunchConfiguration("launch_servo")
    # Both included launches set launch_rviz=false for their own viewers.
    # Resolve the package's choice before those arguments enter the context.
    launch_trace_viewer = IfCondition(LaunchConfiguration("launch_rviz")).evaluate(context)

    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_simulation_gz"), "launch", "ur_sim_control.launch.py"]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "use_sim_time": "true",
            "safety_limits": safety_limits,
            "controllers_file": controllers_file,
            "description_file": description_file,
            "launch_rviz": "false",
            "gazebo_gui": LaunchConfiguration("gazebo_gui"),
        }.items(),
    )

    ur_moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(moveit_launch_file),
        launch_arguments={
            "ur_type": ur_type,
            "use_sim_time": "true",
            "launch_rviz": "false",
            "launch_servo": launch_servo,
        }.items(),
    )

    nodes_to_launch = [
        SetEnvironmentVariable("UR5E_SURFACE_MESH", LaunchConfiguration("workpiece_mesh")),
        SetEnvironmentVariable("UR5E_SURFACE_MESH_SCALE", LaunchConfiguration("workpiece_mesh_scale")),
        SetEnvironmentVariable("UR5E_SURFACE_XYZ", LaunchConfiguration("workpiece_xyz")),
        SetEnvironmentVariable("UR5E_SURFACE_RPY", LaunchConfiguration("workpiece_rpy")),
        ur_control_launch,
        ur_moveit_launch,
    ]
    if launch_trace_viewer:
        kinematics_path = Path(get_package_share_directory("ur_moveit_config")) / "config" / "kinematics.yaml"
        with kinematics_path.open() as stream:
            rviz_kinematics = {"robot_description_kinematics": yaml.safe_load(stream)}
        nodes_to_launch.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", PathJoinSubstitution(
                    [FindPackageShare("ur5e_surface_path"), "rviz", "surface_scan.rviz"]
                )],
                parameters=[{"use_sim_time": True}, rviz_kinematics],
            )
        )

    return nodes_to_launch


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("workpiece_mesh", default_value="", description="Absolute STL path"),
        DeclareLaunchArgument("workpiece_mesh_scale", default_value="0.001", description="STL units in metres"),
        DeclareLaunchArgument("workpiece_xyz", default_value="0 0.65 0", description="Workpiece origin in metres"),
        DeclareLaunchArgument("workpiece_rpy", default_value="0 0 3.141592653589793", description="Workpiece roll, pitch and yaw in radians"),
        DeclareLaunchArgument("gazebo_gui", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
    ]
    # UR specific arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "ur_type",
            description="Type/series of used UR robot.",
            choices=[
                "ur3",
                "ur5",
                "ur10",
                "ur3e",
                "ur5e",
                "ur7e",
                "ur10e",
                "ur12e",
                "ur16e",
                "ur8long",
                "ur15",
                "ur18",
                "ur20",
                "ur30",
            ],
            default_value="ur5e",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        )
    )
    # General arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_simulation_gz"), "config", "ur_controllers.yaml"]
            ),
            description="Absolute path to YAML file with the controllers configuration.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_servo",
            default_value="true",
            description="Launch the MoveIt servo.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur5e_surface_path"), "urdf", "ur5e_cube.urdf.xacro"]
            ),
            description="URDF/XACRO description file (absolute path) with the robot.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_launch_file",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("ur_moveit_config"),
                    "launch",
                    "ur_moveit.launch.py",
                ]
            ),
            description="Absolute path for MoveIt launch file, part of a config package with robot SRDF/XACRO files. Usually the argument "
            "is not set, it enables use of a custom moveit config.",
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])