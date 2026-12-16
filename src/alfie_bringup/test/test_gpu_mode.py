"""gpu_mode: what counts as driving or replying, for how long, and what a
follower makes of it. The node itself is run on a private ROS domain."""
import json
import os
import time

import pytest

from alfie_bringup import gpu_mode as gm

ON = '{"active": true, "state": "ACTIVE"}'
OFF = '{"active": false, "state": "IDLE"}'


def mode(rules, now):
    return rules.decide(now)[0].mode


def test_idle_and_attending():
    r = gm.Rules()
    assert mode(r, 0.0) == gm.IDLE
    r.on_people(1, 10.0)
    assert mode(r, 10.0) == gm.ATTENDING
    r.on_people(0, 11.0)                        # missed for a moment
    assert mode(r, 14.0) == gm.ATTENDING
    assert mode(r, 15.1) == gm.IDLE


def test_a_reply_bridges_the_gap_to_speech():
    r = gm.Rules()
    r.on_people(1, 0.0)
    r.on_generating(True, 0.0)
    assert mode(r, 0.0) == gm.REPLYING          # ahead of the person in view
    r.on_generating(False, 1.0)
    assert mode(r, 2.5) == gm.REPLYING
    r.on_speaking(True, 2.6)
    assert mode(r, 9.0) == gm.REPLYING
    r.on_speaking(False, 10.0)
    assert mode(r, 11.9) == gm.REPLYING
    assert mode(r, 12.1) == gm.IDLE


def test_a_lost_end_of_reply():
    r = gm.Rules()
    r.on_generating(True, 0.0)                  # its False never arrives
    assert mode(r, 119.0) == gm.REPLYING
    assert mode(r, 130.0) == gm.IDLE
    r.on_generating(True, 500.0)                # the next reply still counts
    assert mode(r, 501.0) == gm.REPLYING


def test_a_goal_is_driving_from_the_start_and_a_while_after():
    r = gm.Rules()
    r.on_goal('navigate_to_pose', True, 0.0)
    assert mode(r, 0.0) == gm.DRIVING           # no base command yet
    for t in range(60):
        r.on_base('nav', 0.0, 0.0, 0.0, float(t))     # the guard holds him: zeros
    assert mode(r, 60.0) == gm.DRIVING
    r.on_goal('navigate_to_pose', False, 60.0)
    assert mode(r, 64.9) == gm.DRIVING
    assert mode(r, 65.1) == gm.IDLE


def test_every_action_the_agent_drives_with_counts():
    for action in ('navigate_to_pose', 'backup', 'drive_on_heading', 'spin'):
        assert action in gm.NAV_ACTIONS


def test_nav2_dead_mid_goal():
    r = gm.Rules()
    r.on_goal('navigate_to_pose', True, 0.0)
    r.on_base('nav', 0.2, 0.0, 0.0, 10.0)       # the last thing heard from it
    assert mode(r, 39.0) == gm.DRIVING
    assert mode(r, 46.0) == gm.IDLE


def test_driving_by_hand_but_not_a_stick_at_rest():
    r = gm.Rules()
    r.on_base('joy', 0.0, 0.0, 0.0, 0.0)
    assert mode(r, 0.0) == gm.IDLE
    r.on_base('vr', 0.0, 0.0, -0.3, 1.0)
    assert mode(r, 1.0) == gm.DRIVING
    assert 'idle' not in gm.DRIVERS             # turning to face a talker


def test_localizing():
    r = gm.Rules()
    r.on_localization('{"state": "ok"}', 0.0)
    assert mode(r, 0.0) == gm.IDLE
    r.on_localization('{"state": "looking"}', 1.0)
    assert mode(r, 60.0) == gm.DRIVING
    r.on_localization('{"state": "ok"}', 61.0)
    assert mode(r, 67.0) == gm.IDLE
    r.on_localization('{"state": "moved"}', 100.0)    # ... and the localizer dies
    assert mode(r, 230.0) == gm.IDLE
    r.on_localization('not json', 231.0)
    r.on_localization('[1]', 231.0)


def test_looking_is_repeated_or_forgotten():
    r = gm.Rules()
    r.on_looking(True, 0.0)
    s, why = r.decide(1.0)
    assert s.mode == gm.DRIVING and s.looking and why == 'looking'
    assert r.decide(2.9)[0].looking
    assert not r.decide(3.1)[0].looking
    assert mode(r, 8.0) == gm.IDLE


def test_the_guard_asks_for_depth():
    r = gm.Rules()
    r.on_path_check('not looking', 0.0)
    assert mode(r, 0.0) == gm.IDLE
    r.on_path_check('no depth', 1.0)
    assert mode(r, 1.0) == gm.DRIVING


def test_groot_over_driving_over_replying():
    r = gm.Rules()
    r.on_generating(True, 0.0)
    r.on_goal('navigate_to_pose', True, 0.0)
    s, _ = r.decide(0.0)
    assert s.mode == gm.DRIVING and s.replying  # both are told
    r.groot.on_activate(True, 1.0)
    assert mode(r, 1.0) == gm.GROOT
    r.groot.on_status(ON, 4.0)
    r.groot.on_status(OFF, 5.0)
    assert mode(r, 5.0) == gm.DRIVING


def test_follower():
    f = gm.ModeFollower()
    assert f.state(0.0) is None and not f.background_waits(0.0)
    f.on_text(gm.encode(gm.State(gm.REPLYING, False, True, False)), 1.0)
    assert f.state(2.0).mode == gm.REPLYING and f.background_waits(2.0)
    assert f.state(4.6) is None and not f.background_waits(4.6)       # gpu_mode gone
    f.on_text(gm.encode(gm.State(gm.DRIVING, True, True, True)), 5.0)
    assert not f.background_waits(5.0)          # the errand needs its eyes
    for bad in ('x', '[]', '{}', '{"mode": "warp"}', 'null'):
        f.on_text(bad, 5.1)
    assert f.state(5.2).mode == gm.DRIVING


def test_the_node():
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from alfie_bringup.spin import events_executor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String

    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('GPU_MODE_TEST_DOMAIN', '78')
    rclpy.init()
    try:
        helper = rclpy.create_node('gpu_mode_test')
        # A goal already running when gpu_mode starts (latched by its server).
        goals = helper.create_publisher(
            GoalStatusArray, '/alfie/nav/navigate_to_pose/_action/status', gm.LATCHED)
        talk = helper.create_publisher(Bool, '/alfie/generating', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        goals.publish(GoalStatusArray(
            status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        heard = []
        helper.create_subscription(String, gm.MODE_TOPIC,
                                   lambda m: heard.append(json.loads(m.data)), gm.LATCHED)
        node = gm.GpuModeNode()
        ex = events_executor()
        ex.add_node(node)
        ex.add_node(helper)

        def until(what, timeout=8.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.05)
                if heard and what(heard[-1]):
                    return True
            return False

        assert until(lambda h: h['mode'] == gm.DRIVING), heard
        assert heard[-1]['why'] == 'nav goal'
        goals.publish(GoalStatusArray(
            status_list=[GoalStatus(status=GoalStatus.STATUS_SUCCEEDED)]))
        assert until(lambda h: h['mode'] == gm.IDLE), heard
        talk.publish(Bool(data=True))
        assert until(lambda h: h['mode'] == gm.REPLYING), heard
        n = len(heard)
        assert until(lambda h: len(heard) >= n + 2, 3.0)      # the heartbeat
        node.destroy_node()
        helper.destroy_node()
    finally:
        rclpy.shutdown()
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID')
        else:
            os.environ['ROS_DOMAIN_ID'] = old


def test_it_is_started_with_depth():
    path = os.path.join(os.path.dirname(__file__), '..', 'launch', 'bringup_depth.launch.py')
    with open(path) as f:
        assert "executable='gpu_mode'" in f.read()


if __name__ == '__main__':
    pytest.main([__file__])
