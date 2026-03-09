# This launch file should be able to take in an argument called “port” 
# which we will specify for the puck’s port. Your driver should be able to be 
# launched from the terminal with roslaunch standalone_driver.launch port:="any_port_name".

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # declaring launch arg for the serial port
    port_name_arg = DeclareLaunchArgument(
        'port_name',
        default_value='/dev/ttyUSB0',            # can be overriden when launching
        description='Serial port device path'
    )

    # get the value of the port name arugment
    port_name = LaunchConfiguration('port_name')

    # defining gps_driver node to launch
    gps_driver_node = Node(
            package='gps_driver',
            executable='driver',
            name='gps_driver',
            output='screen',                     # node's output appears directly in the terminal
            parameters=[{
                'serial_port': port_name
            }]
        )

    return LaunchDescription([
        port_name_arg,
        gps_driver_node
    ])