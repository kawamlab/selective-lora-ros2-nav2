import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from connection_interfaces.srv import WiFiConfirm
import subprocess
import time

class AGVClient(Node):
    def __init__(self):
        super().__init__('agv_client')
        self.wifi_client = self.create_client(WiFiConfirm, 'confirm_connection')
        while not self.wifi_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for WiFi confirmation service...')
        self.wifi_req = WiFiConfirm.Request()

        self.last_communication_method = "Wi-Fi"

        # 通信方式の切り替えを受け取るサブスクライバー
        self.subscriber = self.create_subscription(
            String,
            'communication_method',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        # 通信方式が切り替わったときにkobuki_nodeを再起動
        self.get_logger().info(f"Communication switched to: {msg.data}")

        if msg.data == "LoRa" and self.last_communication_method == "Wi-Fi":
            self.restart_kobuki_node()
            self.last_communication_method = "LoRa"

        elif msg.data == "Wi-Fi" and self.last_communication_method == "LoRa":
            self.restart_kobuki_node()
            self.last_communication_method = "Wi-Fi"

    def restart_kobuki_node(self):
        # kobuki_node を再起動
        self.get_logger().info("Restarting kobuki_node...")
        try:
            # 既存のkobuki_nodeを強制終了
            subprocess.run(["ros2", "node", "kill", "/kobuki_node"], check=False)
            time.sleep(0.5)

            # kobuki_nodeをバックグラウンドで再起動
            subprocess.Popen([
                "ros2", "launch", "kobuki_node", "kobuki_node-launch.py"
            ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

            self.get_logger().info("kobuki_node restarted successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to restart kobuki_node: {e}")

    def send_request(self, status):
        self.wifi_req.data = status
        future = self.wifi_client.call_async(self.wifi_req)
        self.get_logger().info('Sending Wi-Fi confirmation request...')
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        if future.result() is not None and future.result().success:
            self.get_logger().info('WiFi confirmation successful')
            return future.result()
        else:
            self.get_logger().error('WiFi confirmation failed')
            return None

def main(args=None):
    rclpy.init(args=args)
    node = AGVClient()

    while rclpy.ok():
        response = node.send_request("A")
        if response is not None and response.success:
            node.get_logger().info('Successfully sent data')
        else:
            node.get_logger().error('Failed to send data')
        time.sleep(1)

    rclpy.shutdown()

if __name__ == '__main__':
    main()

