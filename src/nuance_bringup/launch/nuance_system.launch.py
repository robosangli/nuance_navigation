from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gps_driver'),
                'launch',
                'gps_driver.launch.py'
            )
        )
    )

    vn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('vn_driver'),
                'launch',
                'vn_driver.launch.py'
            )
        )
    )

    return LaunchDescription([
        gps_launch,
        vn_launch
    ])
