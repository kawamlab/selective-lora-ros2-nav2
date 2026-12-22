import rclpy    # ROS2のPythonライブラリをインポート
from rclpy.time import Time # Time型をインポート
from rclpy.duration import Duration # Duration型（ROS2でのtime型）をインポート
from rclpy.lifecycle import Node    # ライフサイクルノードをインポート
from geometry_msgs.msg import TransformStamped, Twist   # TransformStamped型とTwist型をインポート
from tf2_ros import TransformBroadcaster    # TFブロードキャスターをインポート
from tf_transformations import euler_from_quaternion, quaternion_from_euler # オイラー角とクォータニオンを変換するパッケージをインポート
import math
from nav_msgs.msg import Odometry   # Odometry型をインポート
from builtin_interfaces.msg import Time as MsgTime  # builtin_interfacesのTime型をインポート
import time  # timeモジュールをインポート
import struct   # structモジュールをインポート
from decimal import Decimal # Decimal型をインポート（小数点を丸める）
import threading    # threadingモジュールをインポート
from typing import Optional  # Optional型をインポート（型アノテーションのために）
from typing import TextIO, List  # 追加インポート（TextIO, List）
from .submodules.lora import LoRa   # LoRaモジュールをインポート

# int⇔整数化するための倍率を定数として定義
S_POS = 1363481     # ±1500mの範囲をint32で表現。5%のマージンを含む。分解能は7.336e-7 m ≒ 0.7336μm
S_QUAT = 32767      # クォータニオン ±1.00 の範囲をint16で表現。分解能は3.0518e-5
S_VEL = 3120        # ±10m/s(±36km/h)の範囲でint16で表現。5%のマージンを含む。分解能は0.3205e-3 m/s ≒ 0.3205mm/s
ENDIAN = ">"        # エンディアン。struct.pack/unpack のバイト順指定の役割。受信側と必ず一致させる。

EXPECTED_LEN = 22  # ペイロード長 (int32×2 + int16×4 + uint32×1 + uint16×1)の確認に使用

lr = LoRa() # LoRaモジュールのインスタンスを作成


class PCLoRaEstimate(Node):
    def __init__(self) -> None:
        super().__init__('pc_lora_estimate')   # ノード名を'pc_lora_estimate'として初期化

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)   # サブスクライバを作成
        self.broadcaster = TransformBroadcaster(self)   # TFブロードキャスターを作成
        
        # TF推定・パブリッシュ用タイマー(20Hz)
        self.create_timer(0.05, self.estimate_and_publish_tf)

        # LoRa通信モード制御用フラグを宣言（初動はpc_loraノードなので、最初は送信モードに）
        self.pause_pub: bool = True   # 送信フラグを宣言し、True
        self.pause_sub: bool = False   # 受信フラグを宣言し、False

        self.diff_time: Duration = Duration()   # PCとロボットの時間差を保存する変数（時間差をROS2の型で表すためにDuration型を使用）
        self.last_cmd_vel_time: float = time.time()  # 最後のcmd_vel受信時刻を記録

        self.last_vx: float = 0.0   # 最後に受信した並進速度
        self.last_wz: float = 0.0  # 最後に受信した角速度

        self.last_transform: Optional[TransformStamped] = None  # 前回のTransformを保存する変数
        self.last_tf_time = self.get_clock().now()  # 前回のTF送信時刻を保存する変数

        # スレッドに関する変数宣言（LoRa送受信スレッドとTFブロードキャストスレッドを分けるために）
        self.data_lock: threading.Lock = threading.Lock()  # 二つのスレッドの競合を防ぐためのデータ同期用ロック
        # self.received_data_queue: queue.Queue = queue.Queue()  # 受信データを蓄積するためのキュー。スレッドセーフ（複数のスレッドが同時実行されても整合性が保たれるように設計されている）なので追加のロックは不要。
        self.latest_received_transform: Optional[TransformStamped] = None  # 最新の受信TFを保存する変数
        self.received_new_data: bool = False  # 新しいデータ受信フラグ

        self.lora_thread_running: bool = True   # LoRa受信用スレッドの実行フラグ
        self.lora_thread: threading.Thread = threading.Thread(target=self.lora_receive_loop, daemon=True)   # LoRa送受信専用スレッドを作成
        self.lora_thread.start()    # LoRa受信用スレッドを開始

        # 推定モード継続時間の監視用変数
        self.estimation_start_time: Optional[float] = None  # 推定モードが開始された時刻を保存する変数
        self.last_estimation_type: Optional[str] = None   # 最後の推定タイプ（RECEIVED?ESTIMATED?）を保存する変数
        self.stop_command_sent: bool = False     # 停止コマンド送信フラグ（パケットロス対策のため）
        self.mode_switch_time: Optional[float] = None   # LoRa送信/受信モード切り替え時刻を記録

        # TFのタイムスタンプのログファイルを初期化
        self.tf_timestamp_file: TextIO = open('/tmp/com_ws/src/communication_confirm/tf_timestamps_test.txt', 'w')   # 書き込みモードでファイルを開く
        self.tf_timestamp_file.write("TF Timestamp Log\n")  # ヘッダーを書き込む
        self.tf_timestamp_file.write("Format: timestamp_sec.timestamp_nanosec [type]\n")    # フォーマットを書き込む
        self.tf_timestamp_file.write("----------------------------------------\n")  # 区切り線を書き込む
        self.tf_timestamp_file.flush()  # ファイルをフラッシュして内容を保存


    # cmd_velのコールバック関数
    def cmd_vel_callback(self, msg: Twist) -> None:

        self.last_cmd_vel_time: float = time.time()   # cmd_vel受信時刻を記録
        
        # 速度を更新
        self.last_vx: float = msg.linear.x  # cmd_velから並進速度を取得
        self.last_wz: float = msg.angular.z # cmd_velから回転速度を取得

        # # 推定モードをリセット（新しいcmd_velが来たため）
        # self.estimation_start_time: Optional[float] = None    # 推定モード開始時刻をリセット
        self.last_estimation_type: Optional[str] = None  # 直近の推定タイプをリセット
        self.stop_command_sent: bool = False    # 停止コマンド送信フラグをFalseにリセット

        # LoRaを用いて速度指令を送信する処理
        if not self.pause_sub and self.pause_pub:   # 送信フラグのみが有効の場合（LoRa送信モード）
            v_x: float = msg.linear.x  # 並進速度を取得
            w_z: float = msg.angular.z  # 回転速度を取得
            payload: str = self.press_encode(v_x, w_z)  # press_encode関数を用いて速度をバイナリ形式に変換し、ペイロードを作成（出力はString型）

            packet: bytes = lr.make_packet(2, 2, payload)  # アドレスの指定などを行い、パケットを作成（write関数の引数はbytes型なので出力はbytes型）
            lr.write(packet)  # パケットをLoRaで送信
            print(f" Sent LoRa data: v_x={v_x:.3f}, w_z={w_z:.3f}, payload={packet}")

            # 送信後、受信モードに切り替える
            self.pause_sub: bool = True   # 受信フラグを有効に
            self.pause_pub: bool = False  # 送信フラグを無効に


    def press_encode(self, v_x: float, w_z: float) -> bytes:
        """v_x, w_z をスケールして int16 に変換し、バイナリで返す（odometry と同様の方式）。

        返り値は struct.pack による bytes（big-endian）で、受信側は int16 を復元して
        スケールで割る想定です。
        """
        # 範囲チェック（安全のため、ここでは ±10 m/s を上限とする）
        if abs(v_x) >= 10.0 or abs(w_z) >= 10.0:
            # 範囲外はクリップして警告
            print("Warning: cmd_vel out of range, clipping")

        # スケールして int16 に変換（odometry 側の from_int16 と逆変換）
        ivx = int(max(min(round(v_x * S_VEL), 32767), -32768))
        iwz = int(max(min(round(w_z * S_VEL), 32767), -32768))

        # big-endian int16 としてパック
        payload = struct.pack(f"{ENDIAN}hh", ivx, iwz)
        return payload


    # TFブロードキャスト＆TF推定処理を行う関数（メインスレッド）
    def estimate_and_publish_tf(self) -> None:

        current_time: Time = self.get_clock().now()  # 現在の時刻を取得（ロボットの位置推定に使用）
        transform_to_publish: Optional[TransformStamped] = None  # ブロードキャストするTFデータを一時的に保存する変数を宣言
        
        # 新しいLoRaデータがあるかチェック
        with self.data_lock:    # TFをブロードキャストするときに使用する変数を呼び出すとき、二つのスレッドから呼び出されるものはLoRa受信スレッドと競合しないようにロックする

            # 新しいデータを受信したというフラグがTrue＆受信したTFデータがある場合は最新のデータを取り出してTFをブロードキャストする
            if self.received_new_data and self.latest_received_transform:

                transform_to_publish: TransformStamped = self.latest_received_transform # 最新の受信TFデータを取り出す
                self.last_transform: Optional[TransformStamped] = transform_to_publish  # 最新のTFデータをlast_transformに保存
                self.last_tf_time: Time = current_time    # TFデータを取りだした時刻をlast_tf_timeに保存
                self.received_new_data: bool = False    # 新しいデータを受信したというフラグをFalseにリセット

                # 新しいデータがある場合はTFをブロードキャスト
                self.broadcaster.sendTransform(transform_to_publish)    # TFをブロードキャスト
                self.log_tf_timestamp(transform_to_publish.header.stamp, "RECEIVED", transform_to_publish)    # TFのタイムスタンプと現在時刻、タイプ（RECEIVED）をテキストファイルに書き込む
                transform_to_publish = None # 最新のTFデータを一時的に保存する関数をリセットする
                return
        
        # 新しいデータでない場合＆一度でもTFを受信したことがある場合は、そのTFデータを用いて自己位置推定処理を行う
        if self.last_transform is not None:
            # diff_time（ロボット側のオドメトリのタイムスタンプと現在時刻の差 → LoRaでの送信時間 + α）が存在する場合は、それを利用して時間を補正する。delta_t
            if self.diff_time is not None:
                corrected_time: Time = current_time - self.diff_time    # 現在時刻からdiff_timeを減算
                delta_t: float = (corrected_time - self.last_tf_time).nanoseconds * 1e-9
            else:
                delta_t = (current_time - self.last_tf_time).nanoseconds * 1e-9
            
            # cmd_velタイムアウトチェック
            if self.last_cmd_vel_time is not None:
                time_since_last_cmd = time.time() - self.last_cmd_vel_time
                if time_since_last_cmd > 0.1:  # 0.1秒間cmd_velが来ない場合
                    # print("cmd_vel timeout detected")
                    # 位置推定してパブリッシュ
                    updated_transform = self.estimate_position(delta_t, use_diff_time=True)
                    if updated_transform:
                        self.broadcaster.sendTransform(updated_transform)
                        self.last_tf_time = current_time
                        self.log_tf_timestamp(updated_transform.header.stamp, "CMD_VEL_TIMEOUT_ESTIMATED", updated_transform)
                    return

            # 通常の推定処理（LoRa受信モードでデータが来ない場合）
            if not self.pause_pub and self.pause_sub:
                updated_transform = self.estimate_position(delta_t, use_diff_time=True)
                if updated_transform:
                    self.broadcaster.sendTransform(updated_transform)
                    self.last_tf_time = current_time
                    self.log_tf_timestamp(updated_transform.header.stamp, "ESTIMATED", updated_transform)


    # LoRa受信専用スレッド（readline(0.5)をそのまま使用）
    def lora_receive_loop(self) -> None:
        """LoRa受信を専用スレッドで実行し、受信データをキューに格納"""
        while self.lora_thread_running:
            try:
                if not self.pause_pub and self.pause_sub:  # LoRa受信モードなら
                    line = lr.read_all_int()  # LoRaデータを読み取る
                    
                    # lineがNoneまたは空の場合の処理を追加
                    if line is None or len(line) == 0:
                        continue
                        
                    # print(" LoRa data: ", line)
                    line_len = len(line)

                    if line.endswith(b'\r\n'):
                        line = line[:-2]  # \r\nを除去
                    else:
                        line = line

                    # 先頭3バイトはヘッダ（addr_H, addr_L, ch）。それを除いた20Bがペイロード
                    payload = None
                    if len(line) == 3 + EXPECTED_LEN:
                        payload = line[3:]
                    elif len(line) == EXPECTED_LEN:
                        # 何らかの理由でヘッダが付かない場合にも対応
                        payload = line

                    # payloadが存在し、かつ期待される長さの場合のみ処理
                    if payload is not None and len(payload) == EXPECTED_LEN:
                        # print(f"Received LoRa data: {line}")
                        
                        try:
                            ix, iy, iqz, iw, ivx, iwz, time_msec, time_sec = struct.unpack(f"{ENDIAN}iihhhhHI", payload)    # int型
                        except struct.error as e:
                            self.get_logger().warn(f"Struct unpack failed: {e}")
                            continue  # returnではなくcontinueに変更

                        x: float = ix / S_POS  # int32から復元
                        y: float = iy / S_POS  # int32から復元
                        qz: float = self.from_int16(iqz, S_QUAT)
                        w: float = self.from_int16(iw, S_QUAT)
                        vx: float = self.from_int16(ivx, S_VEL)
                        wz: float = self.from_int16(iwz, S_VEL)

                        try:
                            agv_time: float = time_sec + (time_msec / 1000.0)  # タイムスタンプを復元（秒 + ミリ秒/1000）
                            t = TransformStamped()  # TFメッセージ型を作成
                            # AGV時間の妥当性をチェック (1970年～2100年の範囲)
                            current_unix_time = time.time()
                            if agv_time < 0 or agv_time > 4102444800 or abs(agv_time - current_unix_time) > 315576000:  # 10年間の秒数
                                print(f"Warning: AGV time {agv_time} is out of valid range (current: {current_unix_time:.1f}), using current time")
                                t.header.stamp = (self.get_clock().now() - self.diff_time).to_msg()  # 現在の時刻を使用
                            else:
                                # 現在の PC クロック（ROSクロック）
                                clock = self.get_clock()    # PCクロックを取得
                                now: Time = clock.now()   # 現在の時刻を取得

                                # AGV時間をROS Timeに変換（クロックは指定）
                                agv_ros_time = Time(seconds=agv_time, clock_type=clock.clock_type)

                                # 時間差を計算
                                with self.data_lock:
                                    self.diff_time = now - agv_ros_time

                                # タイムスタンプを現在時刻からdiff_timeを減算して設定
                                t.header.stamp = (now - self.diff_time).to_msg()
                                
                        except (ValueError, OverflowError) as e:
                            print(f"Error parsing AGV time '{agv_time}': {e}, using current time")
                            t.header.stamp = self.get_clock().now().to_msg()                       
                        
                        t.header.frame_id = "odom"
                        t.child_frame_id = "base_footprint"
                        t.transform.translation.x = x
                        t.transform.translation.y = y
                        t.transform.translation.z = 0.0
                        t.transform.rotation.x = 0.0
                        t.transform.rotation.y = 0.0
                        t.transform.rotation.z = qz
                        t.transform.rotation.w = w

                        # スレッドセーフにデータを更新
                        with self.data_lock:
                            self.last_vx = vx
                            self.last_wz = wz
                            self.latest_received_transform = t
                            self.received_new_data = True

                            self.pause_sub = False
                            self.pause_pub = True
                            self.mode_switch_time = time.time()  # モード切り替え時刻を記録

                        # self.broadcaster.sendTransform(t)
                        # self.get_logger().info(
                            # f"RECV ({len(payload)}B): x={x:.3f}, y={y:.3f}, qz={qz:.4f}, w={w:.4f}, vx={vx:.3f}, wz={wz:.3f}, t={agv_time:.3f}"
                        # )
                        
                    elif line and len(line) > 0:
                        # ペイロードが期待される長さと異なる場合の警告
                        self.get_logger().warn(f"Unexpected line size: raw={len(line)}B, expected payload={EXPECTED_LEN}B")
                            
                else:
                    # 受信モードでない場合は短時間スリープ
                    time.sleep(0.001)
                
            except Exception as e:
                self.get_logger().error(f'Error in LoRa receive loop: {e}')
                time.sleep(0.1)

    # int16から元の値に復元する関数
    def from_int16(self, val, scale):
        return val / scale

    # TFのタイムスタンプとタイプ、現在時刻をファイルに出力する関数
    def log_tf_timestamp(self, timestamp_msg: MsgTime, tf_type: str = "RECEIVED", transform: Optional[TransformStamped] = None) -> None:
        # TFのタイムスタンプを文字列化
        tf_timestamp_str: str = f"{timestamp_msg.sec}.{timestamp_msg.nanosec:09d}"

        # 現在時刻を取得（ファイル出力用）
        current_time: Time = self.get_clock().now()
        current_sec: int = current_time.nanoseconds // 1_000_000_000
        current_nanosec: int = current_time.nanoseconds % 1_000_000_000
        current_timestamp_str: str = f"{current_sec}.{current_nanosec:09d}"

        # 位置・クォータニオン情報を取得（引数のtransformがなければlast_transformを使う）
        pose_info = ""
        if transform is None:
            transform = getattr(self, 'last_transform', None)
        if transform is not None:
            px = transform.transform.translation.x
            py = transform.transform.translation.y
            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w
            pose_info = f" pos=({px:.6f},{py:.6f}) quat=({qx:.6f},{qy:.6f},{qz:.6f},{qw:.6f})"

        # ファイルに書き込むログエントリ
        log_entry: str = f"{tf_timestamp_str} {pose_info} [{tf_type}] (Current: {current_timestamp_str})\n"
        self.tf_timestamp_file.write(log_entry)
        self.tf_timestamp_file.flush()

        # 推定モードの監視
        self.check_estimation_timeout(tf_type)    # 推定モードが0.3秒間続いた場合の処理

    def check_estimation_timeout(self, tf_type: str) -> None:

        current_time: float = time.time()  # 現在のPC時間を取得
        
        # 推定タイプ（ESTIMATEDまたはCMD_VEL_TIMEOUT_ESTIMATED）かチェック
        is_estimation_type: bool = tf_type in ["ESTIMATED", "CMD_VEL_TIMEOUT_ESTIMATED"]
        
        if is_estimation_type:
            # 推定モードが開始されていない、または異なるタイプの場合は開始時刻を記録
            if self.estimation_start_time is None:
                self.estimation_start_time = current_time
                self.stop_command_sent = False  # 停止コマンドフラグをリセット
                # print(f"self.estimation_start_time: {self.estimation_start_time:.3f}")
                # print(f"Estimation mode started: {tf_type}")
            
            self.last_estimation_type = tf_type
            
            # 2秒間継続した場合
            estimation_duration: float = current_time - self.estimation_start_time
            # print(f"Estimation duration: {estimation_duration:.3f}s for {tf_type}")
            if estimation_duration >= 2.0:
                self.send_stop_command()
                self.stop_command_sent = True  # 重複送信を防ぐ
                print(f"Sent stop command after {estimation_duration:.3f}s of {tf_type}")
                self.estimation_start_time = None  # 推定モードをリセット
            # print(f"Estimation duration: {estimation_duration:.3f}s for {tf_type}")
        else:
            # RECEIVEDの場合は推定モードをリセット
            if tf_type == "RECEIVED":
                self.estimation_start_time = None
                self.last_estimation_type = None
                self.stop_command_sent = False

    # 停止コマンド（v_x=0, w_z=0）をLoRa通信で送信
    def send_stop_command(self) -> None:
        
        # 停止コマンドを作成
        v_x = 0.0  # 並進速度 = 0
        w_z = 0.0  # 回転速度 = 0
        payload = self.press_encode(v_x, w_z)
        packet = lr.make_packet(2, 2, payload)
        lr.write(packet)
        
        # 速度を更新
        self.last_vx = v_x
        self.last_wz = w_z
        
        self.pause_sub = True   # 受信フラグを有効に
        self.pause_pub = False  # 送信フラグを無効に


    def estimate_position(self, delta_t: float, use_diff_time: bool = True) -> Optional[TransformStamped]:

        if not self.last_transform:
            return None

        # ====== ゲイン（必要に応じて調整） ======
        k_v = 0.98   # 直進が進みすぎる場合は下げる
        k_w = 0.95   # 回転しすぎる場合は下げる

        # 現在時刻
        current_time = self.get_clock().now()

        # タイムスタンプ補正
        if use_diff_time and hasattr(self, 'diff_time') and self.diff_time.nanoseconds != 0:
            corrected_time = current_time - self.diff_time
            timestamp_msg = corrected_time.to_msg()
        else:
            timestamp_msg = current_time.to_msg()

        # 前回の位置・姿勢
        last_x = self.last_transform.transform.translation.x
        last_y = self.last_transform.transform.translation.y
        last_qz = self.last_transform.transform.rotation.z
        last_qw = self.last_transform.transform.rotation.w

        # yaw角
        theta_1 = 2.0 * math.atan2(last_qz, last_qw)

        # ====== 補正付き速度 ======
        vx = k_v * self.last_vx
        wz = k_w * self.last_wz

        # ====== 姿勢更新 ======
        delta_theta = wz * delta_t
        theta_2 = theta_1 + delta_theta
        theta_2 = math.atan2(math.sin(theta_2), math.cos(theta_2))  # 正規化

        # ====== 位置更新 ======
        dx = vx * math.cos(theta_1) * delta_t
        dy = vx * math.sin(theta_1) * delta_t
        x_2 = last_x + dx
        y_2 = last_y + dy

        # クォータニオン変換
        qx_2, qy_2, qz_2, qw_2 = quaternion_from_euler(0.0, 0.0, theta_2)

        # 推定TF作成
        estimated_transform = TransformStamped()
        estimated_transform.header.stamp = timestamp_msg
        estimated_transform.header.frame_id = self.last_transform.header.frame_id
        estimated_transform.child_frame_id = self.last_transform.child_frame_id

        estimated_transform.transform.translation.x = x_2
        estimated_transform.transform.translation.y = y_2
        estimated_transform.transform.translation.z = 0.0
        estimated_transform.transform.rotation.x = qx_2
        estimated_transform.transform.rotation.y = qy_2
        estimated_transform.transform.rotation.z = qz_2
        estimated_transform.transform.rotation.w = qw_2

        return estimated_transform
    

    # 時間を加算する関数
    def add_time(self, time_msg: MsgTime, sec: float) -> MsgTime:
        total_nsec = time_msg.sec * 1_000_000_000 + time_msg.nanosec + int(sec * 1_000_000_000)

        new_msg_time = MsgTime()
        new_msg_time.sec = total_nsec // 1_000_000_000
        new_msg_time.nanosec = total_nsec % 1_000_000_000
        return new_msg_time

    # 時間差を減算する関数
    def subtract_time_diff(self, time_msg: MsgTime, diff_duration: object) -> MsgTime:

        # diff_durationがDuration型の場合の処理
        if hasattr(diff_duration, 'nanoseconds'):
            # Duration オブジェクトの場合、nanoseconds属性を直接使用
            diff_nsec = diff_duration.nanoseconds
        
        # diff_durationがmsg形式のDurationの場合の処理
        elif hasattr(diff_duration, 'sec') and hasattr(diff_duration, 'nanosec'):
            # msg形式のDurationの場合
            diff_nsec = diff_duration.sec * 1_000_000_000 + diff_duration.nanosec
        
        # diff_durationがfloatの場合の処理
        else:
            diff_nsec = int(float(diff_duration) * 1_000_000_000)
        
        # 元の時刻をナノ秒に変換
        original_nsec = time_msg.sec * 1_000_000_000 + time_msg.nanosec
        
        # 差分を減算
        result_nsec = original_nsec - diff_nsec
        
        # 負の値になった場合は0に設定
        if result_nsec < 0:
            result_nsec = 0
        
        new_msg_time = MsgTime()
        new_msg_time.sec = result_nsec // 1_000_000_000
        new_msg_time.nanosec = result_nsec % 1_000_000_000
        # print(f"Subtracting diff_duration: {diff_duration}, Result time: {new_msg_time.sec}.{new_msg_time.nanosec:09d}")
        return new_msg_time
    
    # odom_decode関数
    def odom_decode(self, hex_str: str) -> Optional[List[float]]:
        # 16進数の文字列をリストに変換
        hex_list = [int(char, 16) for char in hex_str]
        # print(f"hex_list: {hex_list}")
        float_list = []

        if len(hex_list) == 19:  # 必要なデータ長を確認
            try:
                # x のデコード
                x_sign = (hex_list[0] & 0b1000) >> 3
                x_int = ((hex_list[0] & 0b0111) << 7) | (hex_list[1] << 3) | ((hex_list[2] & 0b1110) >> 1)
                x_dec = ((hex_list[2] & 0b0001) << 6) | (hex_list[3] << 2) | ((hex_list[4] & 0b1100) >> 2)
                x = Decimal(str(x_int)) + Decimal(str(x_dec)) / Decimal('100')
                if x_sign == 1:
                    x = -x

                # y のデコード 
                y_sign = (hex_list[4] & 0b0010) >> 1
                y_int = ((hex_list[4] & 0b0001) << 9) | (hex_list[5] << 5) | (hex_list[6] << 1) | ((hex_list[7] & 0b1000) >> 3)
                y_dec = ((hex_list[7] & 0b0111) << 4) | hex_list[8]
                y = Decimal(str(y_int)) + Decimal(str(y_dec)) / Decimal('100')
                if y_sign == 1:
                    y = -y

                # qz のデコード
                qz_sign = (hex_list[9] & 0b1000) >> 3
                qz_int = (hex_list[9] & 0b0100) >> 2
                qz_dec = ((hex_list[9] & 0b0011) << 5) & (hex_list[10] << 1) | ((hex_list[11] & 0b1000) >> 3)
                qz = Decimal(str(qz_int)) + Decimal(str(qz_dec)) / Decimal('100')
                if qz_sign == 1:
                    qz = -qz

                # w のデコード
                w_sign = (hex_list[11] & 0b0100) >> 2
                w_int = (hex_list[11] & 0b0010) >> 1
                w_dec = (hex_list[11] << 6) | (hex_list[12] << 2) | ((hex_list[13] & 0b1100) >> 2)
                w = Decimal(str(w_int)) + Decimal(str(w_dec)) / Decimal('100')
                if w_sign == 1:
                    w = -w

                # vx のデコード
                vx_sign = (hex_list[13] & 0b0010) >> 1
                vx_int = ((hex_list[13] & 0b0001) << 1) | (hex_list[14] & 0b1000) >> 3
                vx_dec = ((hex_list[14] & 0b0111) << 4) | hex_list[15]
                vx = Decimal(str(vx_int)) + Decimal(str(vx_dec)) / Decimal('100')
                if vx_sign == 1:
                    vx = -vx

                # wz のデコード
                wz_sign = (hex_list[16] & 0b1000) >> 3
                wz_int = (hex_list[16] & 0b0110) >> 1 
                wz_dec = ((hex_list[16] & 0b0001) << 6)| (hex_list[17] << 2) | ((hex_list[18] & 0b1100) >> 2)
                wz = Decimal(str(wz_int)) + Decimal(str(wz_dec)) / Decimal('100')
                if wz_sign == 1:
                    wz = -wz

                # --- デコード結果をリストに格納 ---
                float_list = [float(x), float(y), float(qz), float(w), float(vx), float(wz)]
                return float_list

            except ValueError:
                print("ValueError: invalid hex string")
                return None
        else:
            print("Error: hex string is too short")
            return None

    
    def destroy_node(self) -> None:
        """ノード終了時にスレッドも適切に終了"""
        self.lora_thread_running = False
        if hasattr(self, 'lora_thread') and self.lora_thread.is_alive():
            self.lora_thread.join(timeout=1.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = PCLoRaEstimate()
    once = True  # 初回送信用のフラグ

    try:

        # while rclpy.ok():
        if once:
            # 一度だけ送信
            v_x = 0.0  # 並進速度
            w_z = 0.0  # 回転速度
            payload = node.press_encode(v_x, w_z)
            packet = lr.make_packet(2, 2, payload)

            node.pause_sub = True
            node.pause_pub = False

            lr.write(packet)

            once = False  # 2回目以降はスキップされる
            node.get_logger().info("Sent cmd_vel via LoRa once.")

        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt: shutting down')

    finally:
        # ファイルを閉じる
        if hasattr(node, 'tf_timestamp_file'):
            node.tf_timestamp_file.close()
        node.destroy_node()
        rclpy.shutdown()
