from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='communication_confirm',
            executable='agv_client',
            output='screen',
            respawn=True
        ),
        
        Node(
            package='communication_confirm',
            executable='agv_lora',
            output='screen',
            respawn=True
        )
    ])
