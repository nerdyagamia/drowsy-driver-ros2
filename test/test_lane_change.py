"""Closed-loop tests of the pull-over logic in the 2D world of standalone_sim (no camera)."""
import math

import pytest

from drowsy_car.lane_change import LaneChangeLogic, LaneChangeParams
from drowsy_car.standalone_sim import CAR_L, LANE, World


class PacedWorld(World):
    """Traffic that never pulls away: it stays at its spawn offset (behind the ego,
    inside the 45-degree rear-corner 'mirror' sonar beams)."""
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
    world.merge_gap = None      # traffic rear minus ego front when the lane change starts
    while t < seconds:
        sl, sr = world.sonar('left')[0], world.sonar('right')[0]
        v, w = logic.update(dt, t >= drowsy_at, (sl, 0.0), (sr, 0.0))
        world.step(v, w, dt)
        if not states or states[-1] != logic.state:
            states.append(logic.state)
            if logic.state == 'LANE_CHANGE' and world.traffic[logic.target][2]:
                world.merge_gap = world.tx[logic.target] - CAR_L / 2 - (world.x + 0.13)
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
    assert states == ['CRUISE', 'WAIT_GAP', 'SIGNAL', 'LANE_CHANGE', 'STOPPING', 'STOPPED']
    assert abs(abs(world.y) - 0.5) < 0.05
    # the car that overtook us passed through the rear sensors' blind spot: the lane change
    # may only start once it is completely ahead of our front bumper
    assert world.merge_gap is not None and world.merge_gap > 0.15, world.merge_gap


def test_sensor_geometry():
    """45-degree rear-corner 'mirror' beams: barrier beyond a free lane reads free, a car in
    the adjacent lane ~0.3-0.8 m behind reads blocked, a car alongside or ahead is not seen."""
    logic = LaneChangeLogic(LaneChangeParams())
    world = World(logic.p.cruise_speed)
    world.traffic['left'][2] = world.traffic['right'][2] = False
    for side in ('left', 'right'):
        d = world.sonar(side)[0]
        assert d > logic.p.free_threshold + 0.1 and logic.side_free(d, 0.0), (side, d)
    world.traffic['left'][2] = True
    for off in (-0.35, -0.5, -0.65, -0.8):
        world.tx['left'] = off
        d = world.sonar('left')[0]
        assert not logic.side_free(d, 0.0), (off, d)
    for off in (0.0, 0.3):                    # alongside (blind spot) / ahead: not seen
        world.tx['left'] = off
        assert logic.side_free(world.sonar('left')[0], 0.0)
    assert world.traffic['left'][0] == LANE


def test_blind_spot_hold():
    """After the last echo a side stays blocked for blind_spot_hold seconds."""
    logic = LaneChangeLogic(LaneChangeParams())
    logic.start()
    near, far = (0.4, 0.0), (math.inf, 0.0)
    logic.update(0.1, False, near, far)
    assert 'L=BLOCKED' in logic.info
    t = 0.0
    while t < logic.p.blind_spot_hold - 0.2:
        logic.update(0.1, False, far, far)
        t += 0.1
        assert 'L=BLOCKED' in logic.info, t
    for _ in range(5):
        logic.update(0.1, False, far, far)
    assert 'L=free' in logic.info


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


def test_straighten_gain_only_lengthens_second_arc():
    def arcs(gain):
        logic = LaneChangeLogic(LaneChangeParams(straighten_gain=gain))
        logic.start()
        first = second = 0
        for _ in range(4000):
            _, w = logic.update(0.01, True, (0.1, 0.0), (math.inf, 0.0))
            first += w < 0          # moving right: first arc turns right
            second += w > 0
            if logic.state == 'STOPPED':
                break
        return first, second
    f1, s1 = arcs(1.0)
    f2, s2 = arcs(1.4)
    assert abs(f1 - s1) <= 2 and abs(f1 - f2) <= 1
    assert abs(s2 - 1.4 * s1) <= 3
