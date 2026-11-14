"""Orbbec Gemini 305 wrist camera (Cello). Started by bringup/teleop with with_camera:=true,
or on its own next to a running bringup:

    ros2 launch starai_bringup camera.launch.py

The robot description (with_camera:=true) provides link6 -> camera_mount -> camera_link; the
driver publishes its sensor frames below camera_link. Topics: /camera/color/image_raw,
/camera/depth/image_raw, /camera/depth/points. Needs the apt package ros-$ROS_DISTRO-orbbec-camera
(the Gemini 305 runs with its gemini_301_series launch file).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    orbbec = os.path.join(get_package_share_directory("orbbec_camera"), "launch",
                          "gemini_301_series.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("camera_serial", default_value="",
                              description="Camera serial number ('' = first one found)"),
        DeclareLaunchArgument("depth_registration", default_value="true",
                              description="Align depth to the color image"),
        DeclareLaunchArgument("colored_cloud", default_value="true",
                              description="Publish an RGB point cloud on "
                                          "/camera/depth_registered/points (needs "
                                          "depth_registration)"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(orbbec),
            launch_arguments={
                "camera_name": "camera",  # frames camera_link, ... must match the URDF
                "serial_number": LaunchConfiguration("camera_serial"),
                "depth_registration": LaunchConfiguration("depth_registration"),
                "enable_colored_point_cloud": LaunchConfiguration("colored_cloud"),
            }.items(),
        ),
    ])
