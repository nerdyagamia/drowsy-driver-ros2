"""Alarm follows the driver: stops when they wake up, pull-over still completes (no camera)."""
from drowsy_car.detector import DetectorParams, DrowsinessDetector
from drowsy_car.lane_change import LaneChangeLogic, LaneChangeParams
from drowsy_car.standalone_sim import World


# ------------------------------------------------------------------ LaneChangeLogic
def test_alarm_follows_drowsy_but_pullover_completes():
    logic = LaneChangeLogic(LaneChangeParams())
    world = World(logic.p.cruise_speed)
    world.traffic['left'][2] = True
    world.traffic['right'][2] = False
    world.traffic_moving = True
    logic.start()
    dt, t = 0.02, 0.0
    seen_alarm_off_while_moving = False

    def step(drowsy):
        sl, sr = world.sonar('left')[0], world.sonar('right')[0]
        v, w = logic.update(dt, drowsy, (sl, 0.0), (sr, 0.0))
        world.step(v, w, dt)

    while t < 1.0:
        step(False)
        t += dt
    assert logic.state == 'CRUISE' and not logic.alarm

    step(True)                                   # driver dozes off
    assert logic.alarm
    assert logic.state in ('SIGNAL', 'WAIT_GAP')
    for _ in range(25):
        step(True)
    assert logic.alarm

    for _ in range(int(40.0 / dt)):              # driver wakes up: alarm off, manoeuvre continues
        step(False)
        assert not logic.alarm
        if logic.state not in ('STOPPED',):
            seen_alarm_off_while_moving = True
        if logic.state == 'STOPPED':
            break
    assert seen_alarm_off_while_moving
    assert logic.state == 'STOPPED'
    assert abs(world.y + 0.5) < 0.05             # moved into the free (right) lane
    assert logic.blinker == 'hazard'

    step(True)                                   # dozes off again -> alarm again
    assert logic.alarm
    step(False)
    assert not logic.alarm


def test_alarm_while_idle_follows_drowsy():
    logic = LaneChangeLogic(LaneChangeParams())
    logic.update(0.05, True, (None, 0.0), (None, 0.0))
    assert logic.alarm and logic.state == 'IDLE'
    logic.update(0.05, False, (None, 0.0), (None, 0.0))
    assert not logic.alarm


# ------------------------------------------------------------------ detector temporal logic
def make_detector(**kw):
    det = DrowsinessDetector(DetectorParams(**kw), load_models=False)
    det.s.calibrated = True
    return det


def feed(det, t0, t1, face=True, closed=False, fps=20.0):
    t = t0
    while t < t1 - 1e-9:
        det.update_temporal(t, face, closed)
        t += 1.0 / fps
    return t


def test_detector_unlatches_when_awake():
    det = make_detector(closed_time=1.5, awake_time=2.0)
    t = feed(det, 0.0, 5.0)                       # awake, eyes open
    assert not det.s.drowsy
    t = feed(det, t, t + 2.0, closed=True)        # eyes closed 2 s -> drowsy
    assert det.s.drowsy and 'closed' in det.s.reason
    t = feed(det, t, t + 1.0)                     # open only 1 s: still drowsy
    assert det.s.drowsy
    t = feed(det, t, t + 0.3, closed=True)        # blink-closure resets the wake timer
    t = feed(det, t, t + 1.5)
    assert det.s.drowsy
    t = feed(det, t, t + 0.7)                     # now >= 2 s continuously open
    assert not det.s.drowsy and det.s.reason == 'driver awake'
    t = feed(det, t, t + 5.0)                     # history cleared: no instant re-trigger
    assert not det.s.drowsy
    t = feed(det, t, t + 2.0, closed=True)        # dozes off again -> drowsy again
    assert det.s.drowsy


def test_face_lost_does_not_count_as_awake():
    det = make_detector(no_face_time=3.0, awake_time=2.0)
    t = feed(det, 0.0, 4.0, face=False)
    assert det.s.drowsy and 'face' in det.s.reason
    t = feed(det, t, t + 10.0, face=False)        # still no face -> stays drowsy
    assert det.s.drowsy
    t = feed(det, t, t + 2.1)                     # face back, eyes open
    assert not det.s.drowsy


def test_perclos_does_not_retrigger_after_waking():
    det = make_detector(closed_time=100.0, perclos_window=20.0, perclos_threshold=0.45, awake_time=2.0)
    t = 0.0
    while not det.s.drowsy and t < 30.0:          # half-closed eyes -> PERCLOS trigger
        t = feed(det, t, t + 0.6, closed=True)
        t = feed(det, t, t + 0.4)
    assert det.s.drowsy and 'PERCLOS' in det.s.reason
    t = feed(det, t, t + 2.1)
    assert not det.s.drowsy
    t = feed(det, t, t + 15.0)
    assert not det.s.drowsy


def test_force_drowsy_clears_through_awake_logic():
    det = make_detector(awake_time=2.0)
    t = feed(det, 0.0, 1.0)
    det.force_drowsy('manual test (d key)')
    assert det.s.drowsy
    t = feed(det, t, t + 1.5)
    assert det.s.drowsy and det.awake_progress() > 0.5
    t = feed(det, t, t + 0.6)
    assert not det.s.drowsy
