from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("elbo_description")
    xacro_file = PathJoinSubstitution(
        [package_share, "urdf", "elbo.urdf.xacro"]
    )
    robot_description = {
        "robot_description": ParameterValue(Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " use_ros2_control:=",
                LaunchConfiguration("use_ros2_control"),
            ]
        ), value_type=str)
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("use_ros2_control", default_value="false"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[robot_description],
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                condition=IfCondition(LaunchConfiguration("gui")),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=[
                    "-d",
                    PathJoinSubstitution([package_share, "config", "display.rviz"]),
                ],
            ),
        ]
    )

