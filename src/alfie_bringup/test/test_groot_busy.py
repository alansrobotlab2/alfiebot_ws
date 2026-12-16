from alfie_bringup.groot_busy import GrootBusy

ON = '{"active": true, "state": "RUNNING"}'
OFF = '{"active": false, "state": "IDLE"}'


def test_idle_by_default():
    assert not GrootBusy().busy(0.0)


def test_activate_is_immediate_and_stale_status_ignored():
    g = GrootBusy()
    g.on_status(OFF, 0.0)
    g.on_activate(True, 10.0)
    assert g.busy(10.0)
    g.on_status(OFF, 10.5)          # published before the activation took
    assert g.busy(10.6)
    g.on_status(ON, 11.4)
    assert g.busy(11.5)


def test_run_ends_by_status_or_deactivate():
    g = GrootBusy()
    g.on_activate(True, 0.0)
    g.on_status(ON, 1.0)
    g.on_status(OFF, 30.0)          # task done, e-stop or takeover
    assert not g.busy(30.0)
    g.on_activate(True, 40.0)
    g.on_activate(False, 41.0)
    assert not g.busy(41.0)


def test_client_gone_means_not_busy():
    g = GrootBusy()
    g.on_activate(True, 0.0)
    g.on_status(ON, 1.0)
    assert g.busy(5.9)
    assert not g.busy(6.1)          # no status for > 5 s


def test_bad_status_ignored():
    g = GrootBusy()
    g.on_activate(True, 0.0)
    g.on_status('not json', 0.5)
    g.on_status('[1, 2]', 0.6)
    assert g.busy(1.0)
