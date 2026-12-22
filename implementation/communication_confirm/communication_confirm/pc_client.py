import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from datetime import datetime
from connection_interfaces.srv import GetTime
import subprocess
import time


class PCClient(Node):
    def __init__(self):
        super().__init__('pc_client')
        self.time_client = self.create_client(GetTime, 'get_time_data')
        while not self.time_client.wait_for_service(timeout_sec=1.0): # サービスが利用可能になるまで待機
            print('time service not available, waiting again...')
        self.time_req = GetTime.Request() # リクエストインスタンスの生成.これにリクエストデータが格納される.
        self.pc_lora_process = None  # pc_loraプロセスを管理する変数
        
        # トピックパブリッシャーを作成
        self.command_publisher = self.create_publisher(String, '/pc_client/command', 10)

    def send_request(self, status): # サービスリクエストを送信する関数
        self.time_req.request = status
        future = self.time_client.call_async(self.time_req) # 非同期でサービスリクエストを送信し、その結果を待つためのFutureオブジェクトを取得
        rclpy.spin_until_future_complete(self, future) # futureが完了するまでスピン
        return future.result()
    
    def ensure_package_built(self):
        """パッケージがビルドされていることを確認"""
        try:
            # ビルドコマンドを実行
            result = subprocess.run(
                ['colcon', 'build', '--packages-select', 'communication_confirm'],
                cwd='/tmp/com_ws',
                capture_output=True,
                text=True
            )
            if result.returncode == 0:
                # setup.bashをsource（現在のプロセスには反映されないが確認用）
                subprocess.run(['bash', '-c', 'source install/setup.bash'], 
                            cwd='/tmp/com_ws')
            else:
                print(f"Build failed: {result.stderr}")
        except Exception as e:
            print(f"Build error: {e}")

    def start_pc_lora(self):
        # ビルドを確認してから実行
        self.ensure_package_built()
        
        if self.pc_lora_process is None or self.pc_lora_process.poll() is not None:
            self.pc_lora_process = subprocess.Popen(
                ['ros2', 'launch', 'communication_confirm', 'lora_tf_estimation.launch.py'],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE
            )
            print("lora_tf_estimation.launch.py started.")

    def stop_pc_lora(self):
        # pc_loraを停止する関数
        if self.pc_lora_process is not None and self.pc_lora_process.poll() is None:
            self.pc_lora_process.terminate()
            self.pc_lora_process.wait()
            print("lora_tf_estimation.launch.py stopped.")
            self.pc_lora_process = None

    def publish_command(self, command: str):  # 指令を送信する関数
        msg = String()
        msg.data = command
        self.command_publisher.publish(msg)
        self.get_logger().info(f'Published command: {msg.data}')  
   
    def judge_communication(self, time): #
        timeformated = datetime.strptime(time, "%Y-%m-%d %H:%M:%S") # タイムスタンプをdatetime型に変換
        now = datetime.now() # 現在時刻を取得
        time_diff = now - timeformated # 現在時刻とタイムスタンプの差分を計算

        timeout = 5 # タイムアウト時間
        if time_diff.total_seconds() < timeout:
            return "Wi-Fi"
        else:
            return "LoRa"

def main(args=None):
    rclpy.init(args=args)
    node = PCClient()
    last_communication_method = "Wi-Fi" # 最後に通信した手法を保持

    try:
        while rclpy.ok(): # 1秒おきにデータを送信

            response = node.send_request("A")  # 1バイトのデータを送信
            if response.success:
                print('Successfully sent data')
            else:
                node.get_logger().error('Failed to send data')
                return None
            
            # タイムスタンプを取得
            comfirm_time = response.confirm_time # GetTimeの`confirm_time`フィールドにアクセス
            print(f'Confirm time: {comfirm_time}')

            # 通信手法を判断
            communication_method = node.judge_communication(comfirm_time) # 通信手法を判断する関数を呼び出し
            print(f'Communication method: {communication_method}')

            
            # 通信手法が変わった場合にpc_loraを起動/停止
            if communication_method == "Wi-Fi" and last_communication_method == "LoRa":
                node.stop_pc_lora()  # Wi-Fiの場合はpc_loraを停止
                last_communication_method = communication_method
                print("Wi-Fi is connected.")
            elif communication_method == "LoRa" and last_communication_method == "Wi-Fi":
                node.start_pc_lora()  # LoRaの場合はpc_loraを起動
                last_communication_method = communication_method
                print("LoRa is started.")
            else:
                print("No change in communication method.")

            time.sleep(0.1) # 0.1秒待機

    finally:
        node.publish_command("OFF")  # プログラム終了時にpc_loraを停止
        rclpy.shutdown()

if __name__ == '__main__':
    main()