# We can run your driver with the command roslaunch vn_driver driver.launch port:=”/dev/tty*" Where * can be 
# any port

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

    # defining vn_driver node to launch
    vn_driver_node = Node(
            package='vn_driver',
            executable='driver',
            name='vn_driver',
            output='screen',                     # node's output appears directly in the terminal
            parameters=[{
                'serial_port': port_name
            }]
        )

    return LaunchDescription([
        port_name_arg,
        vn_driver_node
    ])