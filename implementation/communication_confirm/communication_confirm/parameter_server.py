import rclpy
from rclpy.node import Node
from connection_interfaces.srv import WiFiConfirm, GetTime # サービスの定義
from rclpy.callback_groups import ReentrantCallbackGroup # 並列処理をサポート
from datetime import datetime # タイムスタンプを扱う

class ParameterServer(Node):
    def __init__(self):
        super().__init__('parameter_server')
        # サービスの定義

        self.callback_group = ReentrantCallbackGroup()  # 並列処理をサポートするため

        self.srv_set_status = self.create_service(
            WiFiConfirm, 'confirm_connection', self.set_wifi_status_callback, callback_group=self.callback_group)
        self.srv_get_timestamp = self.create_service(
            GetTime, 'get_time_data', self.get_last_timestamp_callback, callback_group=self.callback_group)
        print("Parameter Server has been started.")

        # 初期設定
        self.last_received_timestamp = None  # 最後にメッセージを受信した時刻
        self.timer = self.create_timer(1.0, self.check_timeout)  # タイマー1秒間隔でチェック
        self.timeout_duration = 5  # 5秒
        self.time_last_message = 0  # 最後にメッセージを受信した時間

    def set_wifi_status_callback(self, request, response):
        print(f'Received request: {request}')
        # データを受け取るとタイムスタンプを記録
        self.time_last_message = 0  # 受信時間をリセット
        self.last_received_timestamp = datetime.now()  # 現在の時刻を記録
        print(f'Successfully received data: {self.last_received_timestamp}')
        response.success = True # responseに成功フラグを設定
        return response

    def get_last_timestamp_callback(self, request, response):
        print(f'Received request: {request}')
        # 保持しているタイムスタンプを返す
        if self.last_received_timestamp:
            response.confirm_time = self.last_received_timestamp.strftime("%Y-%m-%d %H:%M:%S")
        else:
            response.confirm_time = "1970-01-01 00:00:00"
        
        response.success = True
        return response

    def check_timeout(self):
        # 毎秒チェックし、5秒間データがない場合はタイムスタンプをクリア
        if self.time_last_message < self.timeout_duration:
            self.time_last_message += 1 # メッセージを受信していない場合はカウントアップ(最大5)
        else:
            self.last_received_timestamp = None  # タイムアウト時にタイムスタンプをリセット

def main(args=None):
    rclpy.init(args=args)
    node = ParameterServer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()