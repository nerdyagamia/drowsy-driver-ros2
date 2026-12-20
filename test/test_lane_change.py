"""Closed-loop tests of the pull-over logic in the 2D world of standalone_sim (no camera)."""
import math

import pytest

from drowsy_car.lane_change import LaneChangeLogic, LaneChangeParams
from drowsy_car.standalone_sim import World


class PacedWorld(World):
    """Traffic that always stays exactly alongside the ego car."""
    def step(self, v, w, dt):
        super().step(v, w, dt)
        for k in self.tx:
            self.tx[k] = self.x + self.traffic[k][1]


def run(left_car, right_car, seconds=40.0, dt=0.02, drowsy_at=3.0, world_cls=World):
    logic = LaneChangeLogic(LaneChangeParams())
    world = world_cls(logic.p.cruise_speed)
    world.traffic['left'][2] = left_car
    world.traffic['right'][2] = right_car
    world.traffic_moving = True
    logic.start()
    t = 0.0
    states = []
    while t < seconds:
        sl, sr = world.sonar('left')[0], world.sonar('right')[0]
        v, w = logic.update(dt, t >= drowsy_at, (sl, 0.0), (sr, 0.0))
        world.step(v, w, dt)
        if not states or states[-1] != logic.state:
            states.append(logic.state)
        t += dt
    return logic, world, states


@pytest.mark.parametrize('left_car,right_car,expected_y,side', [
    (True, False, -0.5, 'right'),
    (False, True, 0.5, 'left'),
    (False, False, -0.5, 'right'),     # both free -> preferred side (right)
])
def test_pulls_over_to_free_lane(left_car, right_car, expected_y, side):
    logic, world, states = run(left_car, right_car)
    assert logic.state == 'STOPPED'
    assert logic.target == side
    assert states[:4] == ['CRUISE', 'SIGNAL', 'LANE_CHANGE', 'STOPPING']
    assert abs(world.y - expected_y) < 0.05, world.y
    assert abs(math.remainder(world.th, 2 * math.pi)) < 0.05
    assert logic.alarm and logic.blinker == 'hazard'


def test_both_blocked_waits_then_merges_behind_traffic():
    logic, world, states = run(True, True, seconds=60.0)
    assert states[:3] == ['CRUISE', 'WAIT_GAP', 'SIGNAL']
    assert logic.state == 'STOPPED'
    assert abs(abs(world.y) - 0.5) < 0.05


def test_no_free_lane_stops_in_lane():
    logic, world, states = run(True, True, world_cls=PacedWorld)
    assert 'WAIT_GAP' in states and 'LANE_CHANGE' not in states
    assert logic.state == 'STOPPED'
    assert abs(world.y) < 0.02


def test_stale_sensors_are_unsafe():
    logic = LaneChangeLogic(LaneChangeParams())
    assert not logic.side_free(2.0, None)
    assert not logic.side_free(2.0, 5.0)
    assert logic.side_free(math.inf, 0.0)
    assert not logic.side_free(0.2, 0.0)
