import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import TransformStamped, TwistStamped, Twist
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler

import math
import time
from typing import Optional


class TfEstimatorNodeNontxt(Node):
    """
    TF推定ノード（pc_lora.py と同一の時刻モデル / ログ出力なし）

    時刻モデル：
      - LoRa受信時に
          * ロボット時刻 T_robot
          * PC時刻 T_pc
        を保存
      - 推定時は
          推定用ロボット時刻 = T_robot + (now_pc - T_pc)

    特徴：
      - diff_time を固定オフセットとして保持しない
      - kobuki_node 再起動後も、次の LoRa packet で自動復旧
      - static TF 不要（動的TF一本）
    """

    # === 推定パラメータ ===
    K_V = 1.02
    K_W = 0.95
    DT_MAX = 0.25

    FRAME_ID = "odom"
    CHILD_FRAME_ID = "base_footprint"

    def __init__(self) -> None:
        super().__init__("tf_estimator_node_nontxt")

        self.broadcaster = TransformBroadcaster(self)

        # subscribers
        self.sub_tf = self.create_subscription(
            TransformStamped, "/lora/transform_raw", self.on_lora_tf, 10
        )
        self.sub_twist = self.create_subscription(
            TwistStamped, "/lora/odom_twist", self.on_lora_twist, 10
        )

        # stop command publisher（元 pc_lora.py の思想）
        self.pub_force_cmd = self.create_publisher(
            Twist, "/lora/force_cmd_vel", 10
        )

        # timer（20Hz）
        self.create_timer(0.05, self.tick)

        # ===== 状態 =====

        # 推定基準姿勢（LoRa未受信時は原点）
        self.last_transform: TransformStamped = self.make_identity_tf(Time())

        # LoRa受信待ち
        self.pending_received_tf: Optional[TransformStamped] = None
        self.received_new_tf: bool = False

        # LoRa由来のオドメトリ速度
        self.last_vx: float = 0.0
        self.last_wz: float = 0.0

        # pc_lora.py と同じ「時刻ペア」
        self.last_lora_robot_time: Optional[Time] = None
        self.last_lora_pc_time: Optional[Time] = None

        # 推定継続監視
        self.estimation_start_time: Optional[float] = None
        self.stop_command_sent: bool = False

    # ===== callbacks =====
    def on_lora_tf(self, msg: TransformStamped) -> None:
        self.pending_received_tf = msg
        self.received_new_tf = True

    def on_lora_twist(self, msg: TwistStamped) -> None:
        self.last_vx = msg.twist.linear.x
        self.last_wz = msg.twist.angular.z

    # ===== helpers =====
    def now_pc(self) -> Time:
        return self.get_clock().now()

    @staticmethod
    def yaw_from_quat(qz: float, qw: float) -> float:
        return 2.0 * math.atan2(qz, qw)

    def make_identity_tf(self, stamp: Time) -> TransformStamped:
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.FRAME_ID
        t.child_frame_id = self.CHILD_FRAME_ID
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, 0.0)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        return t

    # ===== メインループ =====
    def tick(self) -> None:
        now_pc = self.now_pc()

        # 0) LoRa未受信でも TF を出し続ける（Nav2停止防止）
        self.last_transform.header.stamp = now_pc.to_msg()
        self.broadcaster.sendTransform(self.last_transform)

        # 1) LoRa受信があった場合（アンカー更新）
        if self.received_new_tf and self.pending_received_tf is not None:
            received_tf = self.pending_received_tf

            # pc_lora.py と同じ：時刻ペアを保存
            self.last_lora_robot_time = Time.from_msg(received_tf.header.stamp)
            self.last_lora_pc_time = now_pc

            # 姿勢を推定アンカーとして確定
            self.last_transform = received_tf
            self.last_transform.header.stamp = now_pc.to_msg()
            self.broadcaster.sendTransform(self.last_transform)

            # 推定監視リセット
            self.estimation_start_time = None
            self.stop_command_sent = False

            self.received_new_tf = False
            self.pending_received_tf = None
            return

        # 2) 推定可能条件
        if self.last_lora_robot_time is None or self.last_lora_pc_time is None:
            return

        # 3) pc_lora.py と同じ時刻補間
        dt_pc = (now_pc - self.last_lora_pc_time).nanoseconds * 1e-9
        if dt_pc <= 0.0:
            return
        if dt_pc > self.DT_MAX:
            dt_pc = self.DT_MAX

        estimated_robot_time = self.last_lora_robot_time + (now_pc - self.last_lora_pc_time)

        estimated = self.estimate_position(dt_pc, estimated_robot_time)
        if estimated is None:
            return

        # 推定結果を基準として更新
        self.last_transform = estimated
        self.broadcaster.sendTransform(estimated)

        self.check_estimation_timeout("ESTIMATED")

    def estimate_position(self, dt: float, robot_time: Time) -> Optional[TransformStamped]:
        x = self.last_transform.transform.translation.x
        y = self.last_transform.transform.translation.y
        qz = self.last_transform.transform.rotation.z
        qw = self.last_transform.transform.rotation.w

        theta = self.yaw_from_quat(qz, qw)

        vx = self.K_V * self.last_vx
        wz = self.K_W * self.last_wz

        theta2 = theta + wz * dt
        theta2 = math.atan2(math.sin(theta2), math.cos(theta2))

        dx = vx * math.cos(theta) * dt
        dy = vx * math.sin(theta) * dt

        qx, qy, qz2, qw2 = quaternion_from_euler(0.0, 0.0, theta2)

        t = TransformStamped()
        t.header.stamp = robot_time.to_msg()
        t.header.frame_id = self.FRAME_ID
        t.child_frame_id = self.CHILD_FRAME_ID
        t.transform.translation.x = x + dx
        t.transform.translation.y = y + dy
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz2
        t.transform.rotation.w = qw2
        return t

    # ===== 推定タイムアウト（元 pc_lora.py の思想）=====
    def check_estimation_timeout(self, tf_type: str) -> None:
        now = time.time()
        if tf_type == "ESTIMATED":
            if self.estimation_start_time is None:
                self.estimation_start_time = now
            elif (now - self.estimation_start_time) > 2.0 and not self.stop_command_sent:
                self.pub_force_cmd.publish(Twist())
                self.stop_command_sent = True
                self.estimation_start_time = None


def main() -> None:
    rclpy.init()
    node = TfEstimatorNodeNontxt()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
