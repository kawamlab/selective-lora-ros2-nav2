from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node

def generate_launch_description():
    # parameter_serverノードを定義
    parameter_server_node = Node(
        package='communication_confirm',
        executable='parameter_server',
        output='screen'
    )

    # pc_clientノードを定義
    pc_client_node = Node(
        package='communication_confirm',
        executable='pc_client',
        output='screen'
    )

    return LaunchDescription([
        # parameter_serverを起動
        parameter_server_node,

        # parameter_serverが起動した後にpc_clientを起動
        RegisterEventHandler(
            OnProcessStart(
                target_action=parameter_server_node,        # parameter_serverノードの起動をトリガー
                on_start=[pc_client_node]
            )
        )
    ])