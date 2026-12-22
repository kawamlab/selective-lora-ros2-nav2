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
import numpy as np  # NumPyをインポート（カルマンフィルタ用）
from .submodules.lora import LoRa   # LoRaモジュールをインポート

# int⇔整数化するための倍率を定数として定義
S_POS = 1363481     # ±1500mの範囲をint32で表現。5%のマージンを含む。分解能は7.336e-7 m ≒ 0.7336μm
S_QUAT = 32767      # クォータニオン ±1.00 の範囲をint16で表現。分解能は3.0518e-5
S_VEL = 3120        # ±10m/s(±36km/h)の範囲でint16で表現。5%のマージンを含む。分解能は0.3205e-3 m/s ≒ 0.3205mm/s
ENDIAN = ">"        # エンディアン。struct.pack/unpack のバイト順指定の役割。受信側と必ず一致させる。

EXPECTED_LEN = 22  # ペイロード長 (int32×2 + int16×4 + uint32×1 + uint16×1)の確認に使用

lr = LoRa() # LoRaモジュールのインスタンスを作成

class KalmanFilter2D:
    def __init__(self):
        # 状態: [x, y, theta, v, w]
        self.x = np.zeros((5, 1))

        # 共分散
        self.P = np.eye(5) * 0.1

        # プロセスノイズ
        # self.Q = np.diag([0.0004, 0.0004, 0.0003, 0.0001, 0.0003])
        self.Q = np.diag([0.0012, 0.0012, 0.0009, 0.0002, 0.0006])

        # 観測ノイズ（LoRaの位置・姿勢精度に応じて調整）
        self.R = np.diag([0.02, 0.02, 0.052])

        # 観測行列
        self.H = np.array([
            [1, 0, 0, 0, 0],
            [0, 1, 0, 0, 0],
            [0, 0, 1, 0, 0],
        ])

    def predict(self, dt: float):
        theta = self.x[2, 0]

        F = np.eye(5)
        F[0, 3] = math.cos(theta) * dt
        F[1, 3] = math.sin(theta) * dt
        F[2, 4] = dt

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q

    def update(self, z: np.ndarray):
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.P = (np.eye(5) - K @ self.H) @ self.P


class PCLoRaEstimateKalman(Node):
    def __init__(self) -> None:
        super().__init__('pc_lora_estimate_kalman')   # ノード名を'pc_lora_estimate_kalman'として初期化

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

        self.kf = KalmanFilter2D()  # 2Dカルマンフィルタのインスタンスを作成
        self.kf_initialized = False  # カルマンフィルタの初期化フラグ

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
            payload: bytes = self.press_encode(v_x, w_z)  # press_encode関数を用いて速度をバイナリ形式に変換し、ペイロードを作成（出力はbytes型）

            packet: bytes = lr.make_packet_int(2, 2, payload)  # アドレスの指定などを行い、パケットを作成（write関数の引数はbytes型なので出力はbytes型）
            lr.write(packet)  # パケットをLoRaで送信
            print(f" Sent LoRa data: v_x={v_x:.3f}, w_z={w_z:.3f}, payload={packet}")

            # 送信後、受信モードに切り替える
            self.pause_sub: bool = True   # 受信フラグを有効に
            self.pause_pub: bool = False  # 送信フラグを無効に


    # cmd_velを圧縮してペイロードを作成する関数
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
                    updated_transform = self.estimate_position(delta_t)
                    if updated_transform:
                        self.broadcaster.sendTransform(updated_transform)
                        self.last_tf_time = current_time
                        self.log_tf_timestamp(updated_transform.header.stamp, "CMD_VEL_TIMEOUT_ESTIMATED", updated_transform)
                    return

            # 通常の推定処理（LoRa受信モードでデータが来ない場合）
            if not self.pause_pub and self.pause_sub:
                updated_transform = self.estimate_position(delta_t)
                if updated_transform:
                    self.broadcaster.sendTransform(updated_transform)
                    self.last_tf_time = current_time
                    self.log_tf_timestamp(updated_transform.header.stamp, "ESTIMATED", updated_transform)


    def lora_receive_loop(self) -> None:
        """LoRa受信を専用スレッドで実行し、KFにより観測更新を行う"""
        while self.lora_thread_running:
            try:
                if not self.pause_pub and self.pause_sub:  # LoRa受信モード
                    line = lr.read_all_int()

                    if line is None or len(line) == 0:
                        continue

                    if line.endswith(b'\r\n'):
                        line = line[:-2]

                    # ヘッダ除去
                    payload = None
                    if len(line) == 3 + EXPECTED_LEN:
                        payload = line[3:]
                    elif len(line) == EXPECTED_LEN:
                        payload = line

                    if payload is not None and len(payload) == EXPECTED_LEN:
                        try:
                            ix, iy, iqz, iw, ivx, iwz, time_msec, time_sec = struct.unpack(
                                f"{ENDIAN}iihhhhHI", payload
                            )
                        except struct.error as e:
                            self.get_logger().warn(f"Struct unpack failed: {e}")
                            continue

                        # ---- デコード ----
                        x = ix / S_POS
                        y = iy / S_POS
                        qz = self.from_int16(iqz, S_QUAT)
                        qw = self.from_int16(iw, S_QUAT)
                        vx = self.from_int16(ivx, S_VEL)
                        wz = self.from_int16(iwz, S_VEL)

                        theta = 2.0 * math.atan2(qz, qw)

                        # ---- 時刻処理（従来通り）----
                        try:
                            agv_time = time_sec + (time_msec / 1000.0)
                            clock = self.get_clock()
                            now: Time = clock.now()

                            agv_ros_time = Time(
                                seconds=agv_time,
                                clock_type=clock.clock_type
                            )

                            with self.data_lock:
                                self.diff_time = now - agv_ros_time

                            stamp = (now - self.diff_time).to_msg()

                        except Exception:
                            stamp = self.get_clock().now().to_msg()

                        # ---- KF 観測更新 ----
                        z = np.array([[x], [y], [theta]])

                        with self.data_lock:
                            if not self.kf_initialized:
                                # 初回のみ初期化
                                self.kf.x[0, 0] = x
                                self.kf.x[1, 0] = y
                                self.kf.x[2, 0] = theta
                                self.kf.x[3, 0] = vx
                                self.kf.x[4, 0] = wz
                                self.kf_initialized = True
                            else:
                                # 観測として更新（上書きしない）
                                self.kf.update(z)
                                self.kf.x[3, 0] = vx
                                self.kf.x[4, 0] = wz

                            # ---- KF状態 → TF生成 ----
                            kx, ky, ktheta, _, _ = self.kf.x.flatten()
                            qx, qy, qz_f, qw_f = quaternion_from_euler(0.0, 0.0, ktheta)

                            t = TransformStamped()
                            t.header.stamp = stamp
                            t.header.frame_id = "odom"
                            t.child_frame_id = "base_footprint"

                            t.transform.translation.x = float(kx)
                            t.transform.translation.y = float(ky)
                            t.transform.translation.z = 0.0
                            t.transform.rotation.x = qx
                            t.transform.rotation.y = qy
                            t.transform.rotation.z = qz_f
                            t.transform.rotation.w = qw_f

                            # ---- 共有データ更新 ----
                            self.last_vx = vx
                            self.last_wz = wz
                            self.latest_received_transform = t
                            self.received_new_data = True

                            self.pause_sub = False
                            self.pause_pub = True
                            self.mode_switch_time = time.time()

                    elif line and len(line) > 0:
                        self.get_logger().warn(
                            f"Unexpected line size: raw={len(line)}B, expected payload={EXPECTED_LEN}B"
                        )

                else:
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
        packet = lr.make_packet_int(2, 2, payload)
        lr.write(packet)
        
        # 速度を更新
        self.last_vx = v_x
        self.last_wz = w_z
        
        self.pause_sub = True   # 受信フラグを有効に
        self.pause_pub = False  # 送信フラグを無効に


    # 位置推定を行う関数
    def estimate_position(self, delta_t: float, use_diff_time: bool = True) -> Optional[TransformStamped]:

        # カルマンフィルタが初期化されていない場合はNoneを返す
        if not self.kf_initialized:
            return None

        self.kf.predict(delta_t)    # 予測ステップを実行

        x, y, theta, _, _ = self.kf.x.flatten()  # 推定された状態を取得

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, theta) # オイラー角からクォータニオンに変換

        current_time = self.get_clock().now()   # 現在の時刻を取得

        # diff_time（ロボットからPCに送信するときの所要時間）が存在し、nanosecondsが0でない場合は時間補正を行う
        if use_diff_time and self.diff_time.nanoseconds != 0:   
            stamp = (current_time - self.diff_time).to_msg()    # diff_timeを減算してスタンプを作成
        else:
            stamp = current_time.to_msg()

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"

        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        return t       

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
    
    
    def destroy_node(self) -> None:
        """ノード終了時にスレッドも適切に終了"""
        self.lora_thread_running = False
        if hasattr(self, 'lora_thread') and self.lora_thread.is_alive():
            self.lora_thread.join(timeout=1.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = PCLoRaEstimateKalman()
    once = True  # 初回送信用のフラグ

    try:

        # while rclpy.ok():
        if once:
            # 一度だけ送信
            v_x = 0.0  # 並進速度
            w_z = 0.0  # 回転速度
            payload = node.press_encode(v_x, w_z)
            packet = lr.make_packet_int(2, 2, payload)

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
