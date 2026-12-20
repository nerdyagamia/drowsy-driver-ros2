"""ROS 2 node: plays the wake-up alarm on the laptop speakers while /car/alarm is true."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool

from drowsy_car.alarm import Alarm


class AlarmNode(Node):
    def __init__(self):
        super().__init__('alarm')
        self.alarm = Alarm()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/car/alarm', self.on_alarm, latched)
        self.get_logger().info(f'audio player: {self.alarm.player}')

    def on_alarm(self, msg):
        self.alarm.set(msg.data)


def main():
    rclpy.init()
    node = AlarmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.alarm.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
