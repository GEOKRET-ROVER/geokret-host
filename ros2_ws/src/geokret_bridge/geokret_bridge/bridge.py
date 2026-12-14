import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geokret_comms import UdpTransport, Esp32Client, protocol
from std_msgs import msg

class Bridge(Node):
    def __init__(self):
        super().__init__("bridge")
        self.lidar_pub_ = self.create_publisher(msg.String, 'lidar', qos_profile_sensor_data)
        self.imu_pub_ = self.create_publisher(msg.String, 'imu', qos_profile_sensor_data)

        self.esp_client = Esp32Client(UdpTransport())
        self.esp_client.start()

        timer_period = 0.01 # 10ms
        self.timer = self.create_timer(timer_period, self._timer_callback)

    def _timer_callback(self) -> None:
        batches = self.esp_client.get_pending_packets()
        if not batches:
            return
        for batch in batches:
            for point in batch.points:
                msg = self._create_message(point)
                self.lidar_pub_.publish(msg)


    def _create_message(self, point: protocol.ScanPoint) -> msg.String:
        return msg.String(data=f"angle: {point.angle}, dist: {point.dist_cm}")


def main(args=None):

    rclpy.init(args=args)
    bridge = Bridge()
    rclpy.spin(bridge)
    bridge.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
