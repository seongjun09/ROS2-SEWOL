from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    usb_port_arg = DeclareLaunchArgument(
        'usb_port',
        default_value='/dev/ttyACM0',
        description='Arduino USB serial port'
    )

    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate'
    )

    bridge_node = Node(
        package='arduino_serial_bridge',
        executable='arduino_serial_bridge_node',
        name='arduino_serial_bridge',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('usb_port'),
            'baud_rate': ParameterValue(LaunchConfiguration('baud_rate'), value_type=int),
            'wheel_diameter': 0.15,
            'base_width': 0.28,
            'encoder_ppr': 600,
            'max_speed': 1.5,
        }]
    )

    return LaunchDescription([
        usb_port_arg,
        baud_rate_arg,
        bridge_node,
    ])
