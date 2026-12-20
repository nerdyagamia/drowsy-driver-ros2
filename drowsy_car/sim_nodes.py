"""Simulation-only helper nodes (Gazebo Harmonic).

sim_sonar    LaserScan from the gpu_lidar "HC-SR04" cones -> sensor_msgs/Range
             on /ultrasonic/left|right (same topics as the real Arduino bridge)
sim_traffic  drives the other cars (VelocityControl) at cruise speed once the ego car starts
sim_blinker  flashes the orange LED visuals of the car model according to /car/blinker
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SimSonar(Node):
    def __init__(self):
        super().__init__('sim_sonar')
        self.declare_parameter('field_of_view', 0.26)
        self.declare_parameter('min_range', 0.02)
        self.declare_parameter('max_range', 4.0)
        self.pubs = {}
        for side in ('left', 'right'):
            self.pubs[side] = self.create_publisher(Range, f'/ultrasonic/{side}', qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/ultrasonic/{side}/scan',
                                     lambda m, s=side: self.on_scan(s, m), qos_profile_sensor_data)

    def on_scan(self, side, scan):
        vals = [r for r in scan.ranges if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
        r = Range()
        r.header = scan.header
        r.header.frame_id = f'sonar_{side}_link'
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = self.get_parameter('field_of_view').value
        r.min_range = self.get_parameter('min_range').value
        r.max_range = self.get_parameter('max_range').value
        r.range = min(vals) if vals else math.inf          # HC-SR04 reports the nearest echo
        self.pubs[side].publish(r)


class SimTraffic(Node):
    def __init__(self):
        super().__init__('sim_traffic')
        from gz.transport13 import Node as GzNode
        from gz.msgs10.twist_pb2 import Twist
        self.Twist = Twist
        self.declare_parameter('cars', ['traffic_left'])
        self.declare_parameter('speed', 0.25)
        self.gz = GzNode()
        self.pubs = [self.gz.advertise(f'/model/{c}/cmd_vel', Twist)
                     for c in self.get_parameter('cars').value if c]
        self.moving = False
        self.create_subscription(String, '/car/state', self.on_state, LATCHED)
        self.create_timer(0.1, self.tick)

    def on_state(self, msg):
        st = msg.data.split()[0] if msg.data else 'IDLE'
        if st not in ('IDLE', 'ESTOP'):
            self.moving = True
        elif st == 'ESTOP':
            self.moving = False

    def tick(self):
        t = self.Twist()
        t.linear.x = float(self.get_parameter('speed').value) if self.moving else 0.0
        for p in self.pubs:
            p.publish(t)


class SimBlinker(Node):
    ON = (1.0, 0.4, 0.0)
    OFF = (0.25, 0.12, 0.0)

    def __init__(self):
        super().__init__('sim_blinker')
        from gz.transport13 import Node as GzNode
        from gz.msgs10.material_color_pb2 import MaterialColor
        from gz.msgs10.scene_pb2 import Scene
        from gz.msgs10.empty_pb2 import Empty
        self.MaterialColor, self.Scene, self.Empty = MaterialColor, Scene, Empty
        self.declare_parameter('world', 'highway')
        self.declare_parameter('model', 'drowsy_car')
        self.declare_parameter('period', 0.66)
        self.gz = GzNode()
        world = self.get_parameter('world').value
        self.pub = self.gz.advertise(f'/world/{world}/material_color', MaterialColor)
        self.leds = {}          # 'front_left' -> visual name
        self.mode = 'off'
        self.lit = None
        self.create_subscription(String, '/car/blinker', lambda m: setattr(self, 'mode', m.data), LATCHED)
        self.create_timer(0.05, self.tick)

    def find_leds(self):
        world = self.get_parameter('world').value
        ok, scene = self.gz.request(f'/world/{world}/scene/info', self.Empty(), self.Empty, self.Scene, 1000)
        if not ok:
            return
        for model in scene.model:
            if model.name != self.get_parameter('model').value:
                continue
            for link in model.link:
                for vis in link.visual:
                    for key in ('front_left', 'front_right', 'rear_left', 'rear_right'):
                        if f'led_{key}' in vis.name:
                            self.leds[key] = vis.name
        if self.leds:
            self.get_logger().info(f'found blinker LEDs: {sorted(self.leds)}')

    def set_led(self, name, on):
        m = self.MaterialColor()
        m.entity.name = name
        m.entity_match = self.MaterialColor.ALL
        r, g, b = self.ON if on else self.OFF
        for c in (m.ambient, m.diffuse):
            c.r, c.g, c.b, c.a = r, g, b, 1.0
        m.emissive.r, m.emissive.g, m.emissive.b, m.emissive.a = (0.9, 0.25, 0.0, 1.0) if on else (0, 0, 0, 1)
        self.pub.publish(m)

    def tick(self):
        if len(self.leds) < 4:
            self.find_leds()
            return
        phase = (self.get_clock().now().nanoseconds * 1e-9 % self.get_parameter('period').value) \
            < self.get_parameter('period').value / 2
        lit = set()
        if phase and self.mode in ('left', 'hazard'):
            lit |= {'front_left', 'rear_left'}
        if phase and self.mode in ('right', 'hazard'):
            lit |= {'front_right', 'rear_right'}
        if lit != self.lit:
            for key, name in self.leds.items():
                self.set_led(name, key in lit)
            self.lit = lit


def _run(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def sonar_main():
    _run(SimSonar)


def traffic_main():
    _run(SimTraffic)


def blinker_main():
    _run(SimBlinker)
