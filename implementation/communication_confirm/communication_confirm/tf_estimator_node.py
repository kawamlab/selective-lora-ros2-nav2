import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration

from geometry_msgs.msg import TransformStamped, TwistStamped, Twist
from std_msgs.msg import Float64
from builtin_interfaces.msg import Time as MsgTime
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler

from .experiment_log import EventLog, stamp_ns, transform_values, twist_values
import math
import time
from typing import Optional, TextIO
import os
from pathlib import Path
import re

# settings
EXTENSIO_PAYLOAD_SIZE = 0

log_dir = "/tmp/com_ws/src/communication_confirm/"
log_base_name = f"add-exp_tf_timestamps_{EXTENSIO_PAYLOAD_SIZE}"

# log_filename_define
def get_next_log_path( log_dir, base_name):
    log_dir = Path(log_dir)
    pattern = re.compile(
        rf"{re.escape(base_name)}-(\d+)\.txt"
    )
    max_number = 0

    for file in log_dir.glob(f"{base_name}-*.txt"):
        if not file.is_file():
            continue

        match = pattern.fullmatch(file.name)
        
        if match:
            number = int( match.group(1))
            max_number = max( max_number, number)
    
    return log_dir / f"{base_name}-{max_number + 1}.txt"

class TfEstimatorNode(Node):
    """
    TF推定ノード（動的TF一本版：static TFは使わない）

    仕様：
    - LoRa未受信でも「(0,0,0)のTF」を動的TFとして周期publishし続ける（Nav2停止防止）
    - LoRa受信(RECEIVED)が来たら、それを推定のアンカーとして last_transform に確定反映
    - 以降、LoRa未受信区間は LoRa由来の odom(vx,wz) で推定して TF を連続publish
    - ログは従来の tf_timestamps_test.txt と同一書式で出力
    """

    # === 推定ゲイン（必要に応じて調整） ===
    K_V = 1.02
    K_W = 1.01

    # === dtの安全策 ===
    DT_MAX = 0.25  # 大きすぎるdtでジャンプしないよう上限

    # === frame名（環境に合わせて調整可） ===
    FRAME_ID = "odom"
    CHILD_FRAME_ID = "base_footprint"

    def __init__(self) -> None:
        super().__init__("tf_estimator_node")
        self.trace=EventLog(self,"tf_estimator")
        self.declare_parameter("k_v",1.02);self.declare_parameter("k_w",1.01)
        self.K_V=float(self.get_parameter("k_v").value);self.K_W=float(self.get_parameter("k_w").value)
        if not (math.isfinite(self.K_V) and math.isfinite(self.K_W) and 0.8<=self.K_V<=1.2 and 0.8<=self.K_W<=1.2):
            raise ValueError("Gain must be finite and in [0.8,1.2] for this experiment")
        self.trace.emit("settings",k_v=self.K_V,k_w=self.K_W,poll_s=0.05,dt_max_s=self.DT_MAX,force_after_s=2.0)
        self.previous_tick_vx=0.0;self.previous_tick_wz=0.0
        self.has_anchor=False;self.prev_anchor_mono=None;self.prev_anchor_source=None
        self.pending_arrival_mono=None
        self.pending_overwrites=0

        self.broadcaster = TransformBroadcaster(self)

        # subscribers
        self.sub_tf = self.create_subscription(
            TransformStamped, "/lora/transform_raw", self.on_lora_tf, 10
        )
        self.sub_twist = self.create_subscription(
            TwistStamped, "/lora/odom_twist", self.on_lora_twist, 10
        )
        self.sub_offset = self.create_subscription(
            Float64, "/lora/time_offset_sec", self.on_offset, 10
        )

        # stop command publisher（元コード思想）
        self.pub_force_cmd = self.create_publisher(
            Twist, "/lora/force_cmd_vel", 10
        )

        # timer 20Hz
        self.create_timer(0.05, self.tick)

        # ===== state =====
        self.time_offset: Duration = Duration()

        # 推定の基準姿勢（常に存在するようにする：未受信なら(0,0,0)で初期化）
        self.last_transform: TransformStamped = self.make_identity_tf(self.now_corrected())

        # LoRa受信の待ち受け（コールバックで受け、tick側で確定）
        self.pending_received_tf: Optional[TransformStamped] = None
        self.received_new_tf: bool = False

        # LoRa由来の速度（推定入力）
        self.last_vx: float = 0.0
        self.last_wz: float = 0.0

        # dt基準（補正後時刻で統一）
        self.last_corrected_time: Optional[Time] = None

        # 推定継続監視（元コード思想）
        self.estimation_start_time: Optional[float] = None
        self.stop_command_sent: bool = False

        # ===== log file（互換書式）=====
        log_file_path = self.trace.path.with_suffix(".txt")
        self.tf_timestamp_file: TextIO = open(
            log_file_path, "x"
        )

        self.get_logger().info( f"TF log file: {log_file_path}")
        
        self.tf_timestamp_file.write("TF Timestamp Log\n")
        self.tf_timestamp_file.write("Format: timestamp_sec.timestamp_nanosec [type]\n")
        self.tf_timestamp_file.write("----------------------------------------\n")
        self.tf_timestamp_file.flush()
        
        # ===== Navigation status monitoring =====
        
        # Navigation開始・終了を記録したゴールの管理
        self.nav_started_goals = set()
        self.nav_finished_goals = set()
        
        # Action status用QoS
        nav_status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # Navigationの状態監視
        self.sub_nav_status = self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self.on_nav_status,
            nav_status_qos
        )

    # ===== callbacks =====
    def on_lora_tf(self, msg: TransformStamped) -> None:
        self.trace.emit("raw_tf_callback",source_stamp_ns=stamp_ns(msg.header.stamp),pose=transform_values(msg.transform),overwriting_pending=self.received_new_tf)
        if self.received_new_tf:self.pending_overwrites+=1
        self.pending_arrival_mono=time.monotonic_ns()
        self.pending_received_tf = msg
        self.received_new_tf = True

    def on_lora_twist(self, msg: TwistStamped) -> None:
        self.trace.emit("raw_twist_callback",source_stamp_ns=stamp_ns(msg.header.stamp),**twist_values(msg.twist))
        self.last_vx = msg.twist.linear.x
        self.last_wz = msg.twist.angular.z

    def on_offset(self, msg: Float64) -> None:
        self.trace.emit("offset_callback",offset_s=msg.data)
        self.time_offset = Duration(nanoseconds=int(msg.data * 1e9))
    
    def on_nav_status(self, msg: GoalStatusArray) -> None:
        # TFログのCurrentと同じ時刻基準
        current_time = self.get_clock().now()
        current_sec = current_time.nanoseconds // 1_000_000_000
        current_nanosec = current_time.nanoseconds % 1_000_000_000
        current_timestamp_str = (
            f"{current_sec}.{current_nanosec:09d}"
        )
        
        end_status = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
            GoalStatus.STATUS_ABORTED: "ABORTED"
        }
    
        for goal in msg.status_list:
            goal_id = bytes(goal.goal_info.goal_id.uuid).hex()
            status = goal.status
            
            # Navigation開始
            if status == GoalStatus.STATUS_EXECUTING:
                if ((goal_id not in self.nav_started_goals) and (goal_id not in self.nav_finished_goals)):
                    self.nav_started_goals.add(goal_id)
                    self.tf_timestamp_file.write(
                        f"\n[NAVIGATION_START] "
                        f"Goal_ID: {goal_id} "
                        f"(Current: {current_timestamp_str})\n\n"
                    )
                    self.tf_timestamp_file.flush()
            
            # Navigation終了
            elif status in end_status:
                if ((goal_id in self.nav_started_goals) and (goal_id not in self.nav_finished_goals)):
                    self.nav_finished_goals.add(goal_id)
                    self.tf_timestamp_file.write(
                        f"\n[NAVIGATION_END: {end_status[status]}] "
                        f"Goal_ID: {goal_id} "
                        f"(Current: {current_timestamp_str})\n\n"
                    )
                    self.tf_timestamp_file.flush()

    # ===== time helpers =====
    def now_corrected(self) -> Time:
        # 補正後時刻（AGV基準相当）
        return self.get_clock().now() - self.time_offset

    # ===== TF helpers =====
    @staticmethod
    def yaw_from_quat_z_w(qz: float, qw: float) -> float:
        # planar仮定（x=y=0）でyaw算出
        return 2.0 * math.atan2(qz, qw)

    def make_identity_tf(self, corrected_now: Time) -> TransformStamped:
        t = TransformStamped()
        t.header.stamp = corrected_now.to_msg()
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

    # ===== core loop =====
    def tick(self) -> None:
        corrected_now = self.now_corrected()

        # 0) LoRa未受信でも動的TFを出し続ける（Nav2停止防止）
        #    ※ stamp は常に更新して送る
        self.last_transform.header.stamp = corrected_now.to_msg()
        self.broadcaster.sendTransform(self.last_transform)

        # dt基準未設定ならここで基準を置いて終了（次tickから推定できる）
        if self.last_corrected_time is None:
            self.last_corrected_time = corrected_now

        # 1) RECEIVEDが来ているならアンカーとして確定（戻りバグ対策の本丸）
        if self.received_new_tf and self.pending_received_tf is not None:
            received_tf = self.pending_received_tf
            # Snapshot before original in-place overwrite. Source stamp must be captured now.
            old=transform_values(self.last_transform.transform)
            received=transform_values(received_tf.transform)
            source_ns=stamp_ns(received_tf.header.stamp)
            anchor_mono=time.monotonic_ns()
            dt_raw=(corrected_now-self.last_corrected_time).nanoseconds*1e-9
            # A hypothetical final one-step integration using previous tick velocity, not
            # the potentially newly arrived twist. Never changes the published estimator state.
            theta=self.yaw_from_quat_z_w(old["qz"],old["qw"])
            rx_theta=self.yaw_from_quat_z_w(received["qz"],received["qw"])
            wrap=lambda a:math.atan2(math.sin(a),math.cos(a))
            jump=[old["x"]-received["x"],old["y"]-received["y"],wrap(theta-rx_theta)]
            virtual=None;residual=None
            if self.has_anchor and dt_raw>0:
                dt=min(dt_raw,self.DT_MAX)
                px=old["x"]+self.K_V*self.previous_tick_vx*math.cos(theta)*dt
                py=old["y"]+self.K_V*self.previous_tick_vx*math.sin(theta)*dt
                yaw=wrap(theta+self.K_W*self.previous_tick_wz*dt)
                virtual=[px,py,yaw]
                residual=[px-received["x"],py-received["y"],wrap(yaw-rx_theta)]
            self.trace.emit("anchor_correction",first_anchor=not self.has_anchor,
                received_source_ns=source_ns,raw_callback_mono_ns=self.pending_arrival_mono,
                anchor_interval_s=None if self.prev_anchor_mono is None else (anchor_mono-self.prev_anchor_mono)*1e-9,
                source_interval_s=None if self.prev_anchor_source is None else (source_ns-self.prev_anchor_source)*1e-9,
                pending_overwrites=self.pending_overwrites,prior_pose=old,received_pose=received,
                actual_overwrite_residual=jump if self.has_anchor else None,virtual_predicted_xyz_yaw=virtual,
                virtual_residual_x_y_yaw=residual,dt_raw_s=dt_raw,dt_clipped=dt_raw>self.DT_MAX,
                previous_tick_vx=self.previous_tick_vx,previous_tick_wz=self.previous_tick_wz,
                current_vx=self.last_vx,current_wz=self.last_wz,k_v=self.K_V,k_w=self.K_W)
            self.prev_anchor_mono=anchor_mono;self.prev_anchor_source=source_ns
            self.has_anchor=True;self.pending_overwrites=0

            # 受信値を「推定基準」に確定反映（ここが重要）
            self.last_transform = received_tf

            # dt基準も受信タイミングに合わせる
            self.last_corrected_time = corrected_now

            # 受信直後も即反映（上の0)で送った(古い)TFを上書きするイメージ）
            self.last_transform.header.stamp = corrected_now.to_msg()
            self.broadcaster.sendTransform(self.last_transform)

            # log
            self.log_tf_timestamp(received_tf.header.stamp, "RECEIVED", received_tf)

            # 推定監視リセット
            self.estimation_start_time = None
            self.stop_command_sent = False

            # フラグクリア
            self.received_new_tf = False
            self.pending_received_tf = None
            self.previous_tick_vx=self.last_vx;self.previous_tick_wz=self.last_wz
            return

        # 2) 推定（RECEIVEDが無いtickでは推定で更新し続ける）
        dt = (corrected_now - self.last_corrected_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        if dt > self.DT_MAX:
            dt = self.DT_MAX

        estimated = self.estimate_position(dt, corrected_now)
        if estimated is None:
            return

        # 推定結果を基準状態として更新（次tickはこの姿勢から積分）
        self.last_transform = estimated
        self.last_corrected_time = corrected_now

        # publish（上の0)で既に1回送っているが、更新した姿勢で上書き送信）
        self.broadcaster.sendTransform(estimated)

        # log
        self.log_tf_timestamp(estimated.header.stamp, "ESTIMATED", estimated)
        self.trace.emit("estimate",pose=transform_values(estimated.transform),dt_s=dt,vx=self.last_vx,wz=self.last_wz,corrected_stamp_ns=stamp_ns(estimated.header.stamp))
        self.previous_tick_vx=self.last_vx;self.previous_tick_wz=self.last_wz
        self.check_estimation_timeout("ESTIMATED")

    def estimate_position(self, dt: float, corrected_now: Time) -> Optional[TransformStamped]:
        x = self.last_transform.transform.translation.x
        y = self.last_transform.transform.translation.y
        qz = self.last_transform.transform.rotation.z
        qw = self.last_transform.transform.rotation.w

        theta = self.yaw_from_quat_z_w(qz, qw)

        vx = self.K_V * self.last_vx
        wz = self.K_W * self.last_wz

        theta2 = theta + wz * dt
        theta2 = math.atan2(math.sin(theta2), math.cos(theta2))

        dx = vx * math.cos(theta) * dt
        dy = vx * math.sin(theta) * dt

        qx, qy, qz2, qw2 = quaternion_from_euler(0.0, 0.0, theta2)

        t = TransformStamped()
        t.header.stamp = corrected_now.to_msg()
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

    # ===== logging（互換書式）=====
    def log_tf_timestamp(
        self,
        timestamp_msg: MsgTime,
        tf_type: str,
        transform: Optional[TransformStamped]
    ) -> None:
        tf_timestamp_str = f"{timestamp_msg.sec}.{timestamp_msg.nanosec:09d}"

        current_time = self.get_clock().now()
        current_sec = current_time.nanoseconds // 1_000_000_000
        current_nanosec = current_time.nanoseconds % 1_000_000_000
        current_timestamp_str = f"{current_sec}.{current_nanosec:09d}"

        pose_info = ""
        if transform is not None:
            px = transform.transform.translation.x
            py = transform.transform.translation.y
            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w
            pose_info = f" pos=({px:.6f},{py:.6f}) quat=({qx:.6f},{qy:.6f},{qz:.6f},{qw:.6f})"

        self.tf_timestamp_file.write(
            f"{tf_timestamp_str} {pose_info} [{tf_type}] (Current: {current_timestamp_str})\n"
        )
        self.tf_timestamp_file.flush()

    # ===== estimation timeout（元コード思想）=====
    def check_estimation_timeout(self, tf_type: str) -> None:
        now = time.time()
        is_estimation = tf_type in ["ESTIMATED", "CMD_VEL_TIMEOUT_ESTIMATED"]

        if is_estimation:
            if self.estimation_start_time is None:
                self.estimation_start_time = now
                self.stop_command_sent = False

            if (now - self.estimation_start_time) >= 2.0 and not self.stop_command_sent:
                msg = Twist()
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.trace.emit("force_stop_publish",elapsed_s=now-self.estimation_start_time)
                self.pub_force_cmd.publish(msg)

                self.stop_command_sent = True
                self.estimation_start_time = None
        else:
            if tf_type == "RECEIVED":
                self.estimation_start_time = None
                self.stop_command_sent = False

    def destroy_node(self) -> None:
        try:
            self.tf_timestamp_file.close()
        except Exception:
            pass
        self.trace.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = TfEstimatorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
