"""Replay a recorded teleop session on the follower arm.

    ros2 launch starai_bringup replay.launch.py bag:=bags/teleop_20261115_102903 arm:=cello

Runs teleop.launch.py without the Violin and plays only /violin/joint_states from the bag,
so the follower moves exactly as during teleop (slow approach to the first pose, rate
limits, grip limit). Record with the ros2 bag record command in the README.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("starai_bringup"), "launch", "teleop.launch.py")),
        launch_arguments={
            "arm": LaunchConfiguration("arm"),
            "follower_port": LaunchConfiguration("port"),
            "use_mock_hardware": LaunchConfiguration("use_mock_hardware"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "with_camera": LaunchConfiguration("with_camera"),
            "limit_grip": LaunchConfiguration("limit_grip"),
            "with_leader": "false",
        }.items(),
    )
    play = ExecuteProcess(
        cmd=["ros2", "bag", "play", LaunchConfiguration("bag"), "--topics", "/violin/joint_states",
             "--rate", LaunchConfiguration("rate")],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("bag", description="Bag folder recorded during teleop"),
        DeclareLaunchArgument("arm", default_value="cello", description="cello | viola"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0", description="Follower servo bus"),
        DeclareLaunchArgument("rate", default_value="1.0", description="Playback speed"),
        DeclareLaunchArgument("delay", default_value="5.0",
                              description="s to wait for the arm to come up before playing"),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("with_camera", default_value="false"),
        DeclareLaunchArgument("limit_grip", default_value="true"),
        teleop,
        TimerAction(period=LaunchConfiguration("delay"), actions=[play]),
    ])
