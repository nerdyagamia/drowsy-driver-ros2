"""Twist -> wheel PWM mixing used for the ESP32."""
import rclpy
import pytest

from drowsy_car.motor_mixer import MotorMixer


@pytest.fixture(scope='module')
def mixer():
    rclpy.init()
    node = MotorMixer()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_straight_and_stop(mixer):
    assert mixer.mix(0.0, 0.0) == (0, 0)
    l, r = mixer.mix(0.25, 0.0)
    assert l == r and 70 < l < 255


def test_turn_left_right_wheel_faster(mixer):
    l, r = mixer.mix(0.2, 0.6)
    assert r > l > 0


def test_reverse_and_saturation(mixer):
    assert mixer.mix(-5.0, 0.0) == (-255, -255)
