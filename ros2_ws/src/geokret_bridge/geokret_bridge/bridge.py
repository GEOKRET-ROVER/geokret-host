from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geokret_comms import UdpTransport, Esp32Client
from std_msgs import msg

class Bridge(Node):
    def __init__(self):
        super().__init__("bridge")
        self.publisher_ = self.create_publisher(msg.String, 'esp_input', qos_profile_sensor_data)


def main():
    print('Hi from geokret_bridge.')


if __name__ == '__main__':
    main()
