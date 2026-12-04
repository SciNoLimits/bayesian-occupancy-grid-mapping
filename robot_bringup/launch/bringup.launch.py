import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_launch = PathJoinSubstitution(
        [FindPackageShare("robot_gazebo"), "launch", "gazebo.launch.py"]
    )
    
    rviz_config = os.path.join(
        get_package_share_directory("robot_bringup"), "rviz", "bringup.rviz"
    )

    robot_gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch)
    )

    mapper_node = Node(
        package="bayesian_occupancy_grid_mapping",
        executable="mapper_node",
        name="bayesian_mapper_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            robot_gazebo_launch,
            TimerAction(period=3.0, actions=[rviz2]),
            TimerAction(period=6.0, actions=[mapper_node]),
        ]
    )
