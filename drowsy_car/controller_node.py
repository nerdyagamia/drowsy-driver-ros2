"""ROS 2 node: drowsy -> blinker -> pick free lane (side sonars) -> lane change -> stop.

Subscribes  /driver/drowsy (Bool), /ultrasonic/left, /ultrasonic/right (sensor_msgs/Range),
            /car/command (String: start | reset | stop)
Publishes   /cmd_vel (Twist), /car/blinker (String off|left|right|hazard),
            /car/alarm (Bool: follows /driver/drowsy, so it stops when the driver wakes up),
            /car/state (String)
Identical in simulation and on the real car - only the sonar/motor backends differ.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String

from drowsy_car.lane_change import LaneChangeLogic, LaneChangeParams


class ControllerNode(Node):
    def __init__(self):
        super().__init__('lane_change_controller')
        lp = LaneChangeParams()
        for k, v in vars(lp).items():
            self.declare_parameter(k, v)
            setattr(lp, k, type(v)(self.get_parameter(k).value))
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('autostart', False)
        self.declare_parameter('autostart_delay', 6.0)
        self.logic = LaneChangeLogic(lp)
        self.add_on_set_parameters_callback(self.on_params)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_blink = self.create_publisher(String, '/car/blinker', latched)
        self.pub_alarm = self.create_publisher(Bool, '/car/alarm', latched)
        self.pub_state = self.create_publisher(String, '/car/state', latched)
        self.create_subscription(Bool, '/driver/drowsy', self.on_drowsy, latched)
        self.create_subscription(Range, '/ultrasonic/left', lambda m: self.on_range('left', m), qos_profile_sensor_data)
        self.create_subscription(Range, '/ultrasonic/right', lambda m: self.on_range('right', m), qos_profile_sensor_data)
        self.create_subscription(String, '/car/command', self.on_cmd, 10)

        self.drowsy = False
        self.ranges = {'left': (None, None), 'right': (None, None)}   # (dist, stamp_s)
        self.last = None
        self.prev = (None, None, None)
        self.t0 = self.now()
        self.started_auto = False
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info(
            f'ready: cruise {lp.cruise_speed} m/s, lane {lp.lane_width} m, free if side > {lp.free_threshold} m')

    def on_params(self, params):
        """Live tuning: ros2 param set /lane_change_controller cruise_speed 0.1"""
        from rcl_interfaces.msg import SetParametersResult
        lp = self.logic.p
        for prm in params:
            if hasattr(lp, prm.name):
                try:
                    setattr(lp, prm.name, type(getattr(lp, prm.name))(prm.value))
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason=f'bad value for {prm.name}')
                self.get_logger().info(f'{prm.name} = {prm.value}')
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_drowsy(self, msg):
        self.drowsy = msg.data

    def on_range(self, side, msg):
        d = msg.range
        if math.isinf(d) or d > msg.max_range:
            d = math.inf
        self.ranges[side] = (d, self.now())

    def on_cmd(self, msg):
        c = msg.data.strip().lower()
        if c == 'start':
            self.logic.start()
        elif c == 'reset':
            self.drowsy = False
            self.logic.reset(start=False)
        elif c in ('stop', 'estop'):
            self.logic.estop()
        self.get_logger().info(f'command "{c}" -> {self.logic.state}')

    def tick(self):
        t = self.now()
        dt = 0.0 if self.last is None else max(t - self.last, 0.0)
        self.last = t
        if (self.get_parameter('autostart').value and not self.started_auto
                and t - self.t0 >= self.get_parameter('autostart_delay').value):
            self.started_auto = True
            self.logic.start()
        side = {k: (d, None if st is None else t - st) for k, (d, st) in self.ranges.items()}
        v, w = self.logic.update(dt, self.drowsy, side['left'], side['right'])

        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        self.pub_cmd.publish(tw)
        cur = (self.logic.state, self.logic.blinker, self.logic.alarm)
        if cur != self.prev:
            self.pub_state.publish(String(data=self.logic.info))
            self.pub_blink.publish(String(data=self.logic.blinker))
            self.pub_alarm.publish(Bool(data=self.logic.alarm))
            self.get_logger().info(self.logic.info)
            self.prev = cur
        elif int(t * 5) != int((t - dt) * 5):
            # periodic re-send so a (re)connecting ESP32 always gets the current outputs
            self.pub_state.publish(String(data=self.logic.info))
            self.pub_blink.publish(String(data=self.logic.blinker))
            self.pub_alarm.publish(Bool(data=self.logic.alarm))


def main():
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub_cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
