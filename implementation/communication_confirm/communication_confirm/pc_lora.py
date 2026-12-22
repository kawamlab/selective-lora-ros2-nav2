import rclpy    # ROS2のPythonライブラリをインポート
from rclpy.node import Node
from rclpy.time import Time # Time型をインポート
from rclpy.duration import Duration # Duration型（ROS2でのtime型）をインポート

from geometry_msgs.msg import Twist, TransformStamped, TwistStamped   # TransformStamped型とTwist型をインポート
from std_msgs.msg import Float64

import struct   # structモジュールをインポート
import time  # timeモジュールをインポート
import threading    # threadingモジュールをインポート

from .experiment_lora import TraceLoRa
from .experiment_log import EventLog, stamp_ns, twist_values   # LoRaモジュールをインポート

# int⇔整数化するための倍率を定数として定義
S_POS = 1363481     # ±1500mの範囲をint32で表現。5%のマージンを含む。分解能は7.336e-7 m ≒ 0.7336μm
S_QUAT = 32767      # クォータニオン ±1.00 の範囲をint16で表現。分解能は3.0518e-5
S_VEL = 3120        # ±10m/s(±36km/h)の範囲でint16で表現。5%のマージンを含む。分解能は0.3205e-3 m/s ≒ 0.3205mm/s
ENDIAN = ">"        # エンディアン。struct.pack/unpack のバイト順指定の役割。受信側と必ず一致させる。

EXPECTED_LEN = 22  # ペイロード長 (int32×2 + int16×4 + uint32×1 + uint16×1)の確認に使用
EXTENSION_PAYLOAD_SIZE = 0  # dummy data size



class PCLoRaNode(Node):
    """
    推定LoRa送受信ノード（pc_lora_estimate.py の通信部分を分離）
    - cmd_vel は送信トリガにのみ使用
    - 自己位置推定用の速度は LoRa受信 odom(vx,wz) を publish
    """

    def __init__(self) -> None:
        super().__init__("pc_lora")

        self.trace=EventLog(self,"pc_lora")
        self.lr = TraceLoRa(self.trace)
        self.tx_id=0;self.rx_id=0
        self.trace.emit("settings",baud=9600,extension_payload_bytes=0,rssi_legacy_parser="no_rssi")

        # publishers
        self.pub_tf = self.create_publisher(
            TransformStamped, "/lora/transform_raw", 10
        )
        self.pub_twist = self.create_publisher(
            TwistStamped, "/lora/odom_twist", 10
        )
        self.pub_offset = self.create_publisher(
            Float64, "/lora/time_offset_sec", 10
        )

        # subscribers
        self.sub_cmd_vel = self.create_subscription(
            Twist, "/cmd_vel", self.on_cmd_vel, 10
        )
        self.sub_force_cmd_vel = self.create_subscription(
            Twist, "/lora/force_cmd_vel", self.on_force_cmd_vel, 10
        )

        # 送受信モード（元コード踏襲）
        self.pause_pub: bool = True
        self.pause_sub: bool = False

        self.diff_time: Duration = Duration()
        self.data_lock = threading.Lock()

        self.lora_thread_running = True
        self.lora_thread = threading.Thread(
            target=self.lora_receive_loop, daemon=True
        )
        self.lora_thread.start()

        # 起動時に一度 stop を送信（元コード main と同じ）
        self.send_cmd_vel_lora(0.0, 0.0, force=True)
        self.pause_sub = True
        self.pause_pub = False

        self.get_logger().info("LoRaCommNode started (initial stop sent).")

    # ===== helpers =====
    @staticmethod
    def from_int16(val: int, scale: int) -> float:
        return val / scale

    def press_encode(self, v_x: float, w_z: float) -> bytes:
        ivx = int(max(min(round(v_x * S_VEL), 32767), -32768))
        iwz = int(max(min(round(w_z * S_VEL), 32767), -32768))
        return struct.pack(f"{ENDIAN}hh", ivx, iwz)

    # ===== LoRa TX =====
    def send_cmd_vel_lora(self, v_x: float, w_z: float, force: bool = False) -> None:
        payload = self.press_encode(v_x, w_z)
        packet = self.lr.make_packet(2, 2, payload)
        self.tx_id+=1
        self.trace.emit("downlink_attempt",local_tx_id=self.tx_id,payload_hex=payload.hex(),vx=v_x,wz=w_z,force=force)
        self.lr.write(packet)
        self.trace.emit("downlink_write_return",local_tx_id=self.tx_id)

        if force:
            self.pause_sub = True
            self.pause_pub = False

    def on_cmd_vel(self, msg: Twist) -> None:
        self.trace.emit("nav_cmd_vel_callback",**twist_values(msg))
        # 送信モードのときだけ送信（元コード同様）
        if (not self.pause_sub) and self.pause_pub:
            self.send_cmd_vel_lora(msg.linear.x, msg.angular.z)
            self.pause_sub = True
            self.pause_pub = False

    def on_force_cmd_vel(self, msg: Twist) -> None:
        self.trace.emit("force_cmd_vel_callback",**twist_values(msg))
        # 停止コマンド等（モード無視）
        self.send_cmd_vel_lora(msg.linear.x, msg.angular.z, force=True)

    # ===== LoRa RX =====
    def lora_receive_loop(self) -> None:
        while self.lora_thread_running:
            try:
                if (not self.pause_pub) and self.pause_sub:
                    line = self.lr.read_all_int()
                    if not line:
                        continue

                    if line.endswith(b"\r\n"):
                        line = line[:-2]

                    # 受信パケットの末尾に170バイトのダミーが付く場合があるため
                    # 長さが EXPECTED_LEN (+3) または EXPECTED_LEN+170 (+3) のいずれかを許容し、
                    # 末尾170バイトがあれば無視して payload を取り出す。
                    if len(line) in (3 + EXPECTED_LEN, 3 + EXPECTED_LEN + EXTENSION_PAYLOAD_SIZE):
                        start = 3
                        payload = line[start : start + EXPECTED_LEN]
                    elif len(line) in (EXPECTED_LEN, EXPECTED_LEN + EXTENSION_PAYLOAD_SIZE):
                        payload = line[:EXPECTED_LEN]
                    else:
                        self.trace.emit("invalid_uplink_length",size=len(line),frame_hex=line.hex())
                        continue

                    ix, iy, iqz, iw, ivx, iwz, t_ms, t_s = struct.unpack(
                        f"{ENDIAN}iihhhhHI", payload
                    )

                    x = ix / S_POS
                    y = iy / S_POS
                    qz = self.from_int16(iqz, S_QUAT)
                    qw = self.from_int16(iw, S_QUAT)
                    vx = self.from_int16(ivx, S_VEL)
                    wz = self.from_int16(iwz, S_VEL)

                    # 時刻補正
                    agv_time = t_s + t_ms / 1000.0
                    now = self.get_clock().now()
                    agv_ros = Time(seconds=agv_time, clock_type=now.clock_type)

                    with self.data_lock:
                        self.diff_time = now - agv_ros

                    stamp = (now - self.diff_time).to_msg()

                    # Transform
                    tf = TransformStamped()
                    tf.header.stamp = stamp
                    tf.header.frame_id = "odom"
                    tf.child_frame_id = "base_footprint"
                    tf.transform.translation.x = x
                    tf.transform.translation.y = y
                    tf.transform.translation.z = 0.0
                    tf.transform.rotation.z = qz
                    tf.transform.rotation.w = qw

                    # Twist (★自己位置推定用：実オドメトリ速度)
                    tw = TwistStamped()
                    tw.header.stamp = stamp
                    tw.twist.linear.x = vx
                    tw.twist.angular.z = wz

                    # publish
                    self.rx_id+=1
                    self.trace.emit("uplink_decoded",local_rx_id=self.rx_id,payload_hex=payload.hex(),source_stamp_ms=t_s*1000+t_ms,x=x,y=y,qz=qz,qw=qw,vx=vx,wz=wz,offset_ns=self.diff_time.nanoseconds)
                    self.pub_tf.publish(tf)
                    self.pub_twist.publish(tw)

                    off = Float64()
                    off.data = self.diff_time.nanoseconds * 1e-9
                    self.pub_offset.publish(off)
                    self.trace.emit("raw_state_published",local_rx_id=self.rx_id,source_stamp_ns=stamp_ns(stamp))

                    # 受信後は送信モードへ
                    self.pause_sub = False
                    self.pause_pub = True

                else:
                    time.sleep(0.001)

            except Exception as e:
                self.trace.emit("receive_exception",error=repr(e))
                time.sleep(0.1)

    def destroy_node(self) -> None:
        self.lora_thread_running = False
        # Close serial only at shutdown to release legacy blocking read.
        self.lr.close()
        if self.lora_thread.is_alive():
            self.lora_thread.join(timeout=1.0)
        self.trace.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = PCLoRaNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
