from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # TF 推定ノード（先に起動）
    tf_estimator_node = Node(
        package='communication_confirm',   # ← 実際のパッケージ名に合わせる
        executable='tf_estimator_node',
        name='tf_estimator_node',
        output='screen'
    )

    # LoRa 通信ノード（後から起動）
    pc_lora = Node(
        package='communication_confirm',
        executable='pc_lora',
        name='pc_lora',
        output='screen'
    )

    # static_transform_publisherノードの起動設定
    static_tf_pub_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link']
    )

    return LaunchDescription([
        # ① まず TF 推定ノードを起動（待ち受け）
        TimerAction(
            period=1.0,   # 秒（TF側が完全に立ち上がるまでの余裕）
            actions=[tf_estimator_node]
        ),

        # ② 少し待ってから LoRa ノードを起動
        TimerAction(
            period=5.0,   # 秒（TF側が完全に立ち上がるまでの余裕）
            actions=[pc_lora]
        ),
        TimerAction(
            period=5.0,   # 秒（TF側が完全に立ち上がるまでの余裕）
            actions=[static_tf_pub_node]
        ),
    ])
