from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='bno085_uart_rvc',
            executable='bno085_node',
            name='bno085_imu',
            output='screen',
            parameters=[{
                'port': '/dev/imu',
                'baud_rate': 115200,
                'frame_id': 'imu_link',
                'publish_tf': False
            }]
        )
    ])
