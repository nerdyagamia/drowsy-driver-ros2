"""ROS 2 node: /cmd_vel (Twist) -> /motors/pwm (Int16MultiArray [left, right], -255..255).

The ESP32 (micro-ROS) only drives the L298N with the PWM it receives, so all the
calibration (speed, trims, inversion, dead-band) is done here as ROS parameters
and can be tuned live without re-flashing:
    ros2 param set /motor_mixer left_trim 0.92
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int16MultiArray


class MotorMixer(Node):
    def __init__(self):
        super().__init__('motor_mixer')
        self.declare_parameter('wheel_separation', 0.156)   # m between wheel centres
        self.declare_parameter('max_wheel_speed', 0.55)     # m/s at PWM 255 (calibrate!)
        self.declare_parameter('min_pwm', 70)               # TT motors stall below this
        self.declare_parameter('left_trim', 1.0)
        self.declare_parameter('right_trim', 1.0)
        self.declare_parameter('invert_left', False)
        self.declare_parameter('invert_right', False)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate', 20.0)
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.pub = self.create_publisher(Int16MultiArray, '/motors/pwm', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = time.monotonic()

    def to_pwm(self, v, trim, invert):
        vmax = self.get_parameter('max_wheel_speed').value
        pmin = self.get_parameter('min_pwm').value
        if abs(v) < 1e-3:
            return 0
        mag = pmin + (255 - pmin) * min(abs(v) / vmax, 1.0)
        pwm = int(round(min(mag * trim, 255)))
        pwm = pwm if v > 0 else -pwm
        return -pwm if invert else pwm

    def mix(self, v, w):
        half = self.get_parameter('wheel_separation').value / 2.0
        g = self.get_parameter
        return (self.to_pwm(v - w * half, g('left_trim').value, g('invert_left').value),
                self.to_pwm(v + w * half, g('right_trim').value, g('invert_right').value))

    def tick(self):
        v, w = self.cmd
        if time.monotonic() - self.cmd_time > self.get_parameter('cmd_timeout').value:
            v = w = 0.0
        self.pub.publish(Int16MultiArray(data=list(self.mix(v, w))))


def main():
    rclpy.init()
    node = MotorMixer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Int16MultiArray(data=[0, 0]))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
