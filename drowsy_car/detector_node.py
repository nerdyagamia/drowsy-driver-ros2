"""ROS 2 node: laptop camera -> drowsiness detection.

Publishes
  /driver/drowsy        std_msgs/Bool     (latched true until a 'reset' command)
  /driver/ear           std_msgs/Float32
  /driver/eyes_closed   std_msgs/Bool
  /driver/image         sensor_msgs/Image (annotated, if publish_image)
  /car/command          std_msgs/String   (keyboard in the camera window)
Subscribes
  /car/command, /car/state, /car/blinker

Keys in the window: s=start car  r=reset  space=emergency stop  c=recalibrate
                    d=simulate drowsiness (test)  q=quit
"""
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Float32, String
from sensor_msgs.msg import Image

from drowsy_car.detector import DrowsinessDetector, DetectorParams


class DetectorNode(Node):
    def __init__(self):
        super().__init__('drowsiness_detector')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('show_window', True)
        self.declare_parameter('publish_image', False)
        self.declare_parameter('mirror', True)
        dp = DetectorParams()
        for k, v in vars(dp).items():
            self.declare_parameter(k, v)
            setattr(dp, k, type(v)(self.get_parameter(k).value))

        self.det = DrowsinessDetector(dp)
        self.get_logger().info('eye classifier: ' + ('loaded (HOG+SVM, Kaggle dataset)'
                                                     if self.det.classifier else 'not found - EAR only'))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_drowsy = self.create_publisher(Bool, '/driver/drowsy', latched)
        self.pub_ear = self.create_publisher(Float32, '/driver/ear', 10)
        self.pub_closed = self.create_publisher(Bool, '/driver/eyes_closed', 10)
        self.pub_img = self.create_publisher(Image, '/driver/image', 2)
        self.pub_cmd = self.create_publisher(String, '/car/command', 10)
        self.create_subscription(String, '/car/command', self.on_cmd, 10)
        self.create_subscription(String, '/car/state', lambda m: setattr(self, 'car_state', m.data), 10)
        self.create_subscription(String, '/car/blinker', lambda m: setattr(self, 'blinker', m.data), 10)
        self.car_state = ''
        self.blinker = 'off'
        self.force_drowsy = False
        self.last_drowsy = None

        idx = self.get_parameter('camera_index').value
        self.cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.get_parameter('width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.get_parameter('height').value)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open camera {idx}')
        self.show = self.get_parameter('show_window').value
        self.get_logger().info('camera open - keep your eyes open for calibration')

    def on_cmd(self, msg):
        if msg.data == 'reset':
            self.det.reset()
            self.force_drowsy = False
        elif msg.data == 'recalibrate':
            self.det.recalibrate()

    def send(self, cmd):
        self.pub_cmd.publish(String(data=cmd))

    def step(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('camera frame grab failed', throttle_duration_sec=2.0)
            time.sleep(0.05)
            return True
        if self.get_parameter('mirror').value:
            frame = cv2.flip(frame, 1)
        s = self.det.process(frame)
        if self.force_drowsy and not s.drowsy:
            s.drowsy, s.reason = True, 'manual test (d key)'
        drowsy = bool(s.drowsy)
        if drowsy != self.last_drowsy:
            self.pub_drowsy.publish(Bool(data=drowsy))
            if drowsy:
                self.get_logger().warn(f'DRIVER DROWSY: {s.reason}')
            self.last_drowsy = drowsy
        self.pub_ear.publish(Float32(data=float(s.ear)))
        self.pub_closed.publish(Bool(data=bool(s.eyes_closed)))

        if self.show or self.get_parameter('publish_image').value:
            blink_on = int(time.monotonic() * 3) % 2 == 0
            out = self.det.draw(frame, extra_lines=('s:start  r:reset  space:STOP  c:calibrate  d:test  q:quit',),
                                car_state=self.car_state, blinker=self.blinker, blink_on=blink_on)
            if self.get_parameter('publish_image').value:
                msg = Image()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'camera'
                msg.height, msg.width = out.shape[:2]
                msg.encoding, msg.step = 'bgr8', out.shape[1] * 3
                msg.data = out.tobytes()
                self.pub_img.publish(msg)
            if self.show:
                cv2.imshow('Driver monitor', out)
                k = cv2.waitKey(1) & 0xFF
                if k == ord('q'):
                    return False
                elif k == ord('s'):
                    self.send('start')
                elif k == ord('r'):
                    self.send('reset')
                elif k == ord(' '):
                    self.send('stop')
                elif k == ord('c'):
                    self.det.recalibrate()
                elif k == ord('d'):
                    self.force_drowsy = True
        return True

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        while rclpy.ok():
            try:
                if not node.step():
                    break
                rclpy.spin_once(node, timeout_sec=0.0)
            except Exception:
                if not rclpy.ok():      # shutdown (Ctrl-C / launch stop) during a publish
                    break
                raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
