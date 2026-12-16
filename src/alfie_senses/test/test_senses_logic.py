import numpy as np
import pytest

from alfie_senses import bodytrack as bt
from alfie_senses import gestures as g
from alfie_senses import sound_events as se


def standing(arm=None):
    """A person facing the camera, 100 px torso, image y down; ``arm``:
    'point' (right arm straight out sideways), 'raise' (right hand up),
    None (arms hanging)."""
    kp = np.zeros((17, 3))
    kp[:, 2] = 0.9
    kp[g.NOSE, :2] = (200, 60)
    kp[g.L_SHOULDER, :2], kp[g.R_SHOULDER, :2] = (230, 100), (170, 100)
    kp[g.L_HIP, :2], kp[g.R_HIP, :2] = (225, 200), (175, 200)
    kp[g.L_ELBOW, :2], kp[g.L_WRIST, :2] = (235, 150), (238, 195)
    if arm == 'point':
        kp[g.R_ELBOW, :2], kp[g.R_WRIST, :2] = (130, 105), (90, 110)
    elif arm == 'raise':
        kp[g.R_ELBOW, :2], kp[g.R_WRIST, :2] = (150, 70), (150, 30)
    else:
        kp[g.R_ELBOW, :2], kp[g.R_WRIST, :2] = (165, 150), (162, 195)
    return kp


def test_pointing_raised_and_lying():
    assert g.pointing_arm(standing()) is None
    s, w = g.pointing_arm(standing('point'))
    assert tuple(s) == (170, 100) and tuple(w) == (90, 110)
    assert g.pointing_arm(standing('raise')) is None          # straight up isn't pointing
    assert g.hand_raised(standing('raise')) and not g.hand_raised(standing('point'))
    assert not g.lying(standing(), box_wh=(80, 200))
    lying = standing()[:, [1, 0, 2]]                          # rotated 90 deg
    assert g.lying(lying, box_wh=(200, 80))
    assert not g.lying(lying, hip_height_m=0.9)              # bent over a table, not on the floor
    assert g.lying(lying, hip_height_m=0.2)


def test_gesture_state_needs_repeats():
    st = g.GestureState(window=4, need=2, lying_need=3, raised_need=3)
    assert st.update(True, False, True) == (False, False, False)
    assert st.update(True, True, True) == (True, False, False)
    assert st.update(False, True, True) == (True, False, True)
    assert st.update(False, True, True) == (True, True, True)      # raised: 3 of 4


def test_raised_hand_needs_a_clear_confident_lift():
    chin = standing()
    chin[g.R_ELBOW, :2], chin[g.R_WRIST, :2] = (160, 130), (185, 85)   # hand at the chin
    assert not g.hand_raised(chin)                  # 15 px above the shoulder, 25 needed
    unsure = standing('raise')
    unsure[g.R_WRIST, 2] = 0.4
    assert not g.hand_raised(unsure)
    desk = standing('raise')                        # hips hidden: shoulder width is the scale
    desk[[g.L_HIP, g.R_HIP], 2] = 0.1
    assert g.hand_raised(desk)
    desk[g.R_WRIST, 1] = 85                         # 15 px up, 24 needed
    assert not g.hand_raised(desk)
    desk[g.L_SHOULDER, 2] = 0.1                     # no scale at all
    assert not g.hand_raised(desk)


def test_clutter_and_double_boxes_are_not_people():
    assert g.plausible(standing())
    clutter = standing()
    clutter[:, 2] = 0.25
    clutter[:8, 2] = 0.6                            # some lucky points (8 of 17)
    assert not g.plausible(clutter)
    back = standing()                               # from behind: no face, still a person
    back[:5, 2] = 0.1
    assert g.plausible(back)
    again = standing()
    again[:, :2] += 6                               # same joints from a second box
    assert g.same_person(standing(), again, box_height=200)
    other = standing()
    other[:, 0] += 60                               # someone standing beside them
    assert not g.same_person(standing(), other, box_height=200)


def test_ray_to_floor():
    # shoulder 1.4 m up, wrist 0.5 m ahead and 0.3 m lower: hits the floor 2.33 m out
    x, y = g.ray_to_floor((0, 0, 1.4), (0.5, 0, 1.1))
    assert x == pytest.approx(1.4 / 0.6, abs=1e-6) and y == pytest.approx(0)
    x, y = g.ray_to_floor((0, 0, 1.4), (0, 0.5, 1.5))         # pointing up: 3 m along
    assert (x, y) == pytest.approx((0, 3.0))
    assert g.ray_to_floor((1, 1, 1), (1, 1, 1)) is None


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def test_tracker_follows_revives_and_names():
    tr = bt.BodyTracker()
    red, blue = unit([1, 0, 0]), unit([0, 1, 0])
    a = tr.update([bt.BodyDet((0.1, 0.1, 0.3, 0.9), 0.5, red)], 0.0)[0]
    tr.name_from([('Alan', (0.17, 0.12, 0.23, 0.2))])
    assert a.name == 'Alan'
    b = tr.update([bt.BodyDet((0.12, 0.1, 0.32, 0.9), 0.5, red),
                   bt.BodyDet((0.6, 0.1, 0.8, 0.9), 0.5, blue)], 0.3)
    assert b[0] is a and b[1].id != a.id
    # Someone else in the same spot is not Alan (appearance differs).
    c = tr.update([bt.BodyDet((0.12, 0.1, 0.32, 0.9), 0.5, blue)], 0.6)[0]
    assert c is not a
    tr.update([], 5.0)                                         # everyone lost
    assert tr.tracks == [] and len(tr.lost) == 3
    back = tr.update([bt.BodyDet((0.7, 0.1, 0.9, 0.9), 0.5, unit([1, 0.1, 0]))], 20.0)[0]
    assert back.id == a.id and back.name == 'Alan'             # walked back into view
    assert tr.update([bt.BodyDet((0.5, 0.1, 0.6, 0.9), 0.5, unit([0, 0, 1]))], 200.0)[0].name == ''


def test_still_is_judged_in_the_picture():
    tr = bt.BodyTracker()
    box = (0.4, 0.2, 0.5, 0.8)

    def seen(dx, now, dy=0.0):
        b = (box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy)
        return tr.update([bt.BodyDet(b, 0.9)], now)[0].still

    assert not seen(0.0, 0.0)           # seen once: nothing to compare with
    assert seen(0.005, 0.3)             # detector jitter
    assert not seen(0.04, 0.6)          # a step aside: 35 % of the box
    assert seen(0.04, 0.9)
    assert not seen(0.04, 1.2, dy=0.1)  # sits down


def test_event_gate():
    now = [0.0]
    index = {'smoke_alarm': [(0, 'Smoke detector, smoke alarm')], 'knock': [(1, 'Knock')]}
    gate = se.EventGate(index, clock=lambda: now[0])
    s = np.zeros(3)
    s[0], s[1] = 0.5, 0.5
    assert gate.update(s) == [('knock', 'Knock', 0.5)]          # one window is enough
    assert [e for e, *_ in gate.update(s)] == ['smoke_alarm']   # needs two
    now[0] = 5.0
    assert gate.update(s) == []                                 # both cooling down
    now[0] = 100.0
    s[0] = 0.1
    assert [e for e, *_ in gate.update(s)] == ['knock']


def test_events_resolve_against_ast_labels():
    import json
    import os
    path = os.path.expanduser('~/alfiebot_ws/models/ast/config.json')
    if not os.path.isfile(path):
        pytest.skip('AST model not fetched')
    index = se.class_index(json.load(open(path))['id2label'])
    assert set(index) == set(se.EVENTS)


def test_alarm_tone_only_in_band():
    sr = 16000
    t = np.arange(3 * sr) / sr
    on = (t % 1) < 0.5
    alarm = 0.3 * np.sin(2 * np.pi * 3100 * t) * on
    micro = 0.3 * np.sin(2 * np.pi * 2000 * t) * on
    f, tonal = se.dominant_tone(alarm)
    assert abs(f - 3100) < 5 and tonal > 0.5
    scores = np.zeros(527)
    scores[10] = 0.7                                   # 'Beep, bleep'
    assert se.with_alarm_tone(scores, alarm, 10)[se.ALARM_INDEX] == 0.7
    assert se.with_alarm_tone(scores, micro, 10)[se.ALARM_INDEX] == 0.0
    noise = np.random.default_rng(0).normal(0, 0.1, 3 * sr)
    assert se.with_alarm_tone(scores, noise, 10)[se.ALARM_INDEX] == 0.0
