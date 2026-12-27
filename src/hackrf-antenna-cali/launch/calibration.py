from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    calibration_node = Node(
        package='hackrf_antenna_cali',
        executable='main.py',
        name='antenna_calibration_node',
        output='screen',
        parameters=[
            {'out_file': 'lookup.json'},
            {'frequency': 2480.00e6},
            {'target_link': 'odom'},
            {'base_link': 'base_link'},
            {'antenna_link': 'antenna_link_1'},
            {'beacon_distance': 2.0},
            {'cmd': '/cmd_vel'},
            {'rssi_threshold': -26.5},
            {'step': 10.0},
        ],
    )
    ld.add_action(calibration_node)
    return ld
