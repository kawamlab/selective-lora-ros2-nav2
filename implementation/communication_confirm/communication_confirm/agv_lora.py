import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool # サービス型のSetBoolをインポート
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from .experiment_lora import TraceLoRa
from .experiment_log import EventLog, stamp_ns, pose_values, twist_values
import sys
import time
import struct
from decimal import Decimal


# 定数定義
S_POS = 1363481     # m → 0.1mm 換算 (±214km, 小数第4位精度)
S_QUAT = 32767    # クォータニオン -1.0000～+1.0000 → int16
S_VEL = 3120       # m/s → 0.01m/s (±109m/s, 小数第2位精度)
ENDIAN = ">"      # エンディアン。受信側と必ず一致

EXTENSION_PAYLOAD_SIZE = 0  # 拡張ペイロードサイズ（バイト）



class AGVLoRaNode(Node):
    def __init__(self):
        super().__init__('agv_lora')
        self.trace=EventLog(self,'agv_lora')
        self.lr=TraceLoRa(self.trace)
        self.trace.emit('settings',baud=9600,receive_poll_s=0.2,extension_payload_bytes=0,rssi_legacy_parser='no_rssi')
        self.tx_id=0;self.rx_id=0
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10) # AGVからの位置情報を受信するためのサブスクライバーを作成
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10) # AGVへの速度指令を送信するためのパブリッシャーを作成
        self.create_timer(0.2, self.publish_twist_msg)
        self.last_seconds = 0
        self.pause_pub = False # 送信を一時停止するためのフラグ
        self.pause_sub = True # 受信を一時停止するためのフラグ
        self.last_sent_time = time.time()  # LoRaデータ送信時刻
        self.timeout_duration = 10.0  # タイムアウト時間（秒）
        self.last_odom_sent_time = 0  # 最後にodomデータを送信した時刻
        self.odom_send_interval = 300.0  # 5分間隔（300秒）
        # self.create_timer(1.0, self.check_timeout)  # タイムアウト監視用タイマー
        # self.enable_service = self.create_service(SetBool, 'agv_comswitch', self.enable_callback)
    
    def publish_twist_msg(self):
        if not self.pause_pub and self.pause_sub: # 受信のみが有効の場合

            line = self.lr.read_all_int()
            if line is None or len(line) == 0:
                return

            if line.endswith(b'\r\n'):
                line = line[:-2]

            payload = None
            # ペイロードは int16×2 = 4 バイトを想定
            if len(line) == 3 + 4:
                payload = line[3:]
            elif len(line) == 4:
                payload = line

            if payload is None:
                # 想定外のサイズ
                self.trace.emit("invalid_downlink_length",size=len(line),frame_hex=line.hex())
                print(f"Invalid twist payload size: {len(line)}")
                return

            try:
                ivx, iwz = struct.unpack(f"{ENDIAN}hh", payload)
            except struct.error as e:
                self.trace.emit("invalid_downlink_decode",error=str(e),frame_hex=line.hex())
                print(f"Struct unpack failed: {e}")
                return

            vx = ivx / S_VEL
            wz = iwz / S_VEL

            twist_msg = Twist()
            twist_msg.linear.x = float(vx)
            twist_msg.linear.y = 0.0
            twist_msg.linear.z = 0.0
            twist_msg.angular.x = 0.0
            twist_msg.angular.y = 0.0
            twist_msg.angular.z = float(wz)

            print(f"Received cmd_vel via LoRa: vx={vx}, wz={wz}")
            self.rx_id+=1
            self.trace.emit("downlink_decoded",local_rx_id=self.rx_id,payload_hex=payload.hex(),vx=vx,wz=wz)
            self.pub.publish(twist_msg)
            self.trace.emit("cmd_vel_published",local_rx_id=self.rx_id,**twist_values(twist_msg))
            self.pause_pub = True
            self.pause_sub = False

        
    def odom_callback(self, msg):
        self.trace.emit("odom",source_stamp_ns=stamp_ns(msg.header.stamp),pose=pose_values(msg.pose.pose),twist=twist_values(msg.twist.twist))

        if not self.pause_sub and self.pause_pub:   # 送信のみが有効の場合
            # --- データ取得 ---

            x = msg.pose.pose.position.x
            y = msg.pose.pose.position.y
            qz = msg.pose.pose.orientation.z
            w = msg.pose.pose.orientation.w
            vx = msg.twist.twist.linear.x
            wz = msg.twist.twist.angular.z
            # print(f"x: {x}, y: {y}, qx: {qx}, qy: {qy}, w : {w}, vx: {vx}, wz: {wz}")

            current_system_time = time.time()
            timestamp = msg.header.stamp
            time_sec = int(timestamp.sec)  # 秒部分をint型で取得
            time_msec = int(timestamp.nanosec / 1e6)  # ナノ秒をミリ秒に変換してint型で取得            self.last_agv_time = current_system_time  # 時刻送信時刻を更新

            # nanoseconds = timestamp.nanosec
            # agv_time = seconds - self.last_seconds
            # self.last_seconds = seconds
            # print(f"last_seconds: {self.last_seconds}")
            # print(f"agv_time: {agv_time}")
            
            # --- スケーリング ---
            ix  = self.to_int32(x, S_POS)   # int32で1000m対応
            iy  = self.to_int32(y, S_POS)   # int32で1000m対応
            iqz = self.to_int16(qz, S_QUAT)
            iw  = self.to_int16(w,  S_QUAT)
            ivx = self.to_int16(vx, S_VEL)  # S_VEL=300
            iwz = self.to_int16(wz, S_VEL)  # S_VEL=300

            # ペイロード構築 (int32×2 + int16×4 + uint16×1 + uint32×1) = 22バイト ---
            payload = struct.pack(f"{ENDIAN}iihhhhHI", ix, iy, iqz, iw, ivx, iwz, time_msec, time_sec)
            # print("Sending payload:", payload)

            # パケット構築と送信
            packet = self.lr.make_packet_int(0, 2, payload)

            # 送信パケットの末尾に改行コードがあれば削除する
            # 受信側で CRLF を想定しているため、改めて末尾に CRLF を付与する
            packet = packet.rstrip(b'\r\n')

            # 170バイトのダミーパケットを末尾に追加し、その後に CRLF を付与
            extension_payload = b'\x00' * EXTENSION_PAYLOAD_SIZE
            terminator = b'\r\n'
            packet_with_dummy = packet + extension_payload + terminator

            print(f"send packet: {packet_with_dummy} (len={len(packet_with_dummy)})")
            self.tx_id+=1
            self.trace.emit("uplink_attempt",local_tx_id=self.tx_id,payload_hex=payload.hex(),source_stamp_ns=stamp_ns(msg.header.stamp),wire_stamp_ms=time_sec*1000+time_msec,frame_size=len(packet_with_dummy))
            self.lr.write(packet_with_dummy)
            self.trace.emit("uplink_write_return",local_tx_id=self.tx_id)
            self.last_sent_time = time.time()

            # --- 次の処理へ切替 ---
            self.pause_sub = True
            self.pause_pub = False

    # 値をスケーリングしてint16化
    def to_int16(self, val, scale):
        val_i = int(round(val * scale))
        return max(min(val_i, 32767), -32768)  # 範囲クリップ
    
    # 値をスケーリングしてint32化
    def to_int32(self, val, scale):
        val_i = int(round(val * scale))
        return max(min(val_i, 2147483647), -2147483648)  # 範囲クリップ

    
    # 符号判定
    def encode_signed(self, val, sign_shift=3):
        sign = 1 if val < 0 else 0      #　符号ビット
        abs_val = abs(val)      # 絶対値を取得
        int_part = int(abs_val)     # 整数部分を取得
        dec_part = int((Decimal(str(abs_val)) - Decimal(str(int_part))) * 100)      # 小数部分を取得

        return sign, int_part, dec_part
    
    # 浮動小数点数の精度を指定して丸める
    def reduce_precision(self, float_num, precision=2):
        try:
            float_num = round(float_num, precision)
            return float_num
        except ValueError:
            return None  


def main():
    rclpy.init()
    node = None
    try:
        node=AGVLoRaNode()
        time.sleep(1.0)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.lr.close()
            node.trace.close()
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
