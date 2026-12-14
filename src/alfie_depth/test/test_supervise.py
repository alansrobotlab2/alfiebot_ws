"""supervise.Watch: when a depth launch that is still running counts as stalled."""
from alfie_depth.supervise import stream_of, Watch


def run(watch, t0, t1, camera=True, depth=False, step=0.1):
    """Feed frames from t0 to t1; returns the first stall reason, or None."""
    n = int(round((t1 - t0) / step))
    for i in range(n + 1):
        t = t0 + i * step
        if camera:
            watch.camera(t)
        if depth:
            watch.depth(t)
        why = watch.stalled(t)
        if why:
            return why
    return None


def make():
    return Watch(grace_s=90.0, stall_s=45.0, input_gap_s=2.0, max_grace_s=900.0)


def test_healthy_pipeline_is_left_alone():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 20.0) is None                    # starting up
    assert run(w, 20.0, 600.0, depth=True) is None


def test_no_depth_after_the_start_is_stalled():
    # 2026-12-09: 3 of 21 nodes loaded, every process alive, no depth.
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 89.0) is None
    why = run(w, 89.0, 95.0)
    assert why and 'no depth yet' in why


def test_depth_that_stops_is_stalled_after_stall_s():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    assert run(w, 200.1, 244.0) is None
    why = run(w, 244.0, 250.0)
    assert why and 'no depth for' in why


def test_camera_outage_restarts_nothing():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    for t in range(200, 900, 5):                        # camera and depth both gone
        assert w.stalled(float(t)) is None


def test_camera_back_gets_stall_s_before_depth_is_missed():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    # Camera out for 4 minutes (a USB hub reset), then back with depth: fine.
    assert run(w, 440.0, 480.0) is None                 # 40 s of frames, depth not yet
    assert run(w, 480.0, 600.0, depth=True) is None
    # Out again, then back without depth: stalled once frames ran for stall_s.
    assert run(w, 800.0, 844.0) is None
    assert run(w, 844.0, 850.0)


def test_never_any_camera_is_not_a_stall():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 600.0, camera=False) is None


def test_stalled_starts_back_off_and_depth_resets_it():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 100.0)
    w.restarted()
    w.start(100.0)
    assert run(w, 100.0, 275.0) is None                 # grace is now 180 s
    assert run(w, 275.0, 285.0)
    w.restarted()
    assert w.grace_s == 360.0
    for _ in range(5):
        w.restarted()
    assert w.grace_s == 900.0
    w.start(1000.0)
    w.depth(1001.0)
    assert w.grace_s == 90.0


def test_not_started_is_not_stalled():
    w = make()
    w.camera(5.0)
    assert w.stalled(500.0) is None


def test_stream_of():
    assert stream_of([]) == 'full'
    assert stream_of(['rate_hz:=5.0', 'stream:=wide']) == 'wide'


def groot_run(watch, t0, t1, step=0.1):
    """A GR00T run from t0 to t1: camera frames, no depth (stereo_decode is
    paused), the client's 1 Hz status saying active. Returns the first stall
    reason, or None."""
    watch.groot_activate(True, t0)
    n = int(round((t1 - t0) / step))
    for i in range(n + 1):
        t = t0 + i * step
        watch.camera(t)
        if i % int(round(1.0 / step)) == 0:
            watch.groot_status('{"active": true}', t)
        why = watch.stalled(t)
        if why:
            return why
    watch.groot_activate(False, t1)
    watch.groot_status('{"active": false}', t1 + 3.0)    # after ACTIVATE_HOLD_S
    return None


def test_gr00t_run_pauses_depth_without_a_stall():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    assert groot_run(w, 200.0, 500.0) is None            # 5 min of policy, no depth


def test_stall_clock_starts_over_when_the_run_ends():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    assert groot_run(w, 200.0, 300.0) is None
    assert run(w, 300.0, 344.0) is None                  # depth not back yet: still within stall_s
    why = run(w, 344.0, 350.0)
    assert why and 'no depth' in why


def test_depth_back_after_the_run_is_healthy():
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    assert groot_run(w, 200.0, 300.0) is None
    assert run(w, 300.0, 900.0, depth=True) is None


def test_a_gone_client_is_not_a_run():
    # activate True, then no status at all: after GrootBusy's 5 s timeout the
    # pause no longer covers a silent pipeline.
    w = make()
    w.start(0.0)
    assert run(w, 0.0, 200.0, depth=True) is None
    w.groot_activate(True, 200.0)
    why = run(w, 200.0, 260.0)
    assert why and 'no depth' in why
