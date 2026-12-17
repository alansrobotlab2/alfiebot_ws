"""health_monitor's judging (no ROS)."""
import json

from alfie_bringup.health_monitor import Health, literal, read_meminfo


def services(**states):
    """services/status with the given groups: name='running' | 'stopped' | ..."""
    sysd = {'running': ('active', 'running'), 'done': ('active', 'exited'),
            'stopped': ('inactive', 'dead'), 'failed': ('failed', 'failed')}
    groups = []
    for name, st in states.items():
        restarts = 0
        if isinstance(st, tuple):
            st, restarts = st
        a, s = sysd[st]
        groups.append({'group': name, 'active': a, 'sub': s, 'restarts': restarts})
    return {'groups': groups}


def low(temp=33, volt=12.0, status=0, calibrated=True, fault=False, streaming=True):
    servo = {'enabled': True, 'temp': temp, 'volt': volt, 'load': 0.0, 'current': 0.0,
             'status': status, 'moving': False, 'pos': 0.0}
    return {'servos': [dict(servo) for _ in range(15)],
            'back': {'calibrated': calibrated, 'fault_latched': fault, 'error_code': 0,
                     'stall_count': 0, 'position': 0.34, 'board_temp': 34},
            'imu': {'streaming': streaming, 'reliable': True},
            'cmd': [0, 0, 0], 'cur': [0, 0, 0]}


def healthy(h, t, **groups):
    """Every periodic hw input fresh at time t."""
    h.put('services', services(**(groups or {'hw': 'running', 'init': 'done'})), t)
    h.put('mux', {'estop': False, 'owners': {'head': 'idle', 'eyes': 'idle'}}, t)
    h.put('picos', {'boards': {n: {'age': 0.02, 'present': True, 'silent': False,
                                   'resets': 0, 'gave_up': False}
                               for n in ('drive', 'back', 'head', 'left_arm', 'right_arm')},
                    'hubs': {}}, t)
    h.inputs['low'] = (t, low())
    h.inputs['jetson'] = (t, {'cpu_temp': 60, 'gpu_temp': 55, 'power_mode': 'MAXN',
                              'disk_pct': 50, 'wifi_connected': True, 'wifi_dbm': -40})
    h.inputs['mecanum'] = (t, {'board_temp': 30})
    h.put('estop', False, t)


def keys(snap):
    return {i['key']: i['level'] for i in snap['issues']}


def test_all_well_is_ok_and_idle():
    h = Health()
    healthy(h, 100)
    snap = h.snapshot(100.5, {'available_gb': 20, 'swap_used_gb': 0})
    assert snap['level'] == 'ok', snap['issues']
    assert snap['activity'] == {'kind': 'idle', 'text': 'Idle'}
    assert snap['bringup'] == 'ready'       # from the init group: robot_init has exited
    json.dumps(snap)                        # it goes out as JSON


def test_estop_is_bad_and_logged():
    h = Health()
    healthy(h, 100)
    h.put('estop', True, 101)
    snap = h.snapshot(101)
    assert snap['level'] == 'bad'
    assert snap['headline'] == 'E-stopped'
    assert snap['activity']['kind'] == 'estop'
    assert snap['events'][-1]['text'] == 'E-stop engaged'
    h.put('estop', False, 102)
    assert h.snapshot(102)['events'][-1]['text'] == 'E-stop reset'


def test_a_silent_board_is_bad():
    h = Health()
    healthy(h, 100)
    boards = json.loads(json.dumps(h.get('picos')))
    boards['boards']['back'].update(age=7.0, silent=True)
    h.put('picos', boards, 101)
    snap = h.snapshot(101)
    assert keys(snap)['pico:back'] == 'bad'
    assert 'back board silent' in snap['headline']
    assert any(e['text'] == 'back board went silent' for e in snap['events'])


def test_silence_of_a_stopped_group_is_no_issue():
    h = Health()
    healthy(h, 100, hw='running', init='done', agent='stopped', groot='stopped')
    snap = h.snapshot(200)    # nothing heard from the agent or GR00T at all
    assert not any(k.startswith('stale:agent') or k.startswith('stale:groot')
                   for k in keys(snap))
    assert snap['agent'] == {'group': 'stopped'}


def test_silence_of_a_running_group_is():
    h = Health()
    healthy(h, 100, hw='running', init='done', agent='running')
    assert 'stale:agent' in keys(h.snapshot(110))


def test_old_robot_state_is_bad():
    h = Health()
    healthy(h, 100)
    h.put('services', services(hw='running', init='done'), 105)
    assert keys(h.snapshot(105))['stale:low'] == 'bad'


def test_a_restart_is_logged_and_warned_for_a_while():
    h = Health()
    healthy(h, 100, hw='running', init='done', camera='running')
    h.put('services', services(hw='running', init='done', camera=('running', 1)), 101)
    snap = h.snapshot(101)
    assert keys(snap)['restart:camera'] == 'warn'
    assert snap['events'][-1]['text'].startswith('camera restarted')
    healthy(h, 800, hw='running', init='done', camera=('running', 1))
    assert 'restart:camera' not in keys(h.snapshot(800))


def test_a_failed_group():
    h = Health()
    healthy(h, 100, hw='running', init='done', nav='running')
    h.put('services', services(hw='running', init='done', nav='failed'), 101)
    snap = h.snapshot(101)
    assert keys(snap)['svc:nav'] == 'bad'
    assert snap['events'][-1]['text'] == 'nav failed'


def test_vr_taking_and_releasing_the_body():
    h = Health()
    healthy(h, 100)
    h.put('mux', {'owners': {'left_arm': 'vr', 'right_arm': 'vr', 'head': 'vr',
                             'base': 'vr'}}, 101)
    snap = h.snapshot(101)
    assert snap['events'][-1]['text'] == 'VR took the base, head, left arm, right arm'
    assert snap['activity']['kind'] == 'vr'
    h.put('mux', {'owners': {'head': 'idle'}}, 102)
    assert h.snapshot(102)['events'][-1]['text'] == 'VR let go'


def test_hot_servo_with_hysteresis():
    h = Health()
    healthy(h, 100)
    h.inputs['low'] = (100, low(temp=61))
    assert keys(h.snapshot(100))['servo_t:0'] == 'bad'
    h.inputs['low'] = (101, low(temp=58))     # under 60 but within the dead band
    assert keys(h.snapshot(101))['servo_t:0'] == 'bad'
    h.inputs['low'] = (102, low(temp=56))
    assert keys(h.snapshot(102))['servo_t:0'] == 'warn'
    h.inputs['low'] = (103, low(temp=50))
    assert 'servo_t:0' not in keys(h.snapshot(103))


def test_servo_voltage_sag_clears_in_volts():
    h = Health()
    healthy(h, 100)
    h.inputs['low'] = (100, low(volt=10.8))   # a load sag
    assert keys(h.snapshot(100))['servo_v:0'] == 'warn'
    h.inputs['low'] = (101, low(volt=11.2))   # within the 0.3 V band
    assert keys(h.snapshot(101))['servo_v:0'] == 'warn'
    h.inputs['low'] = (102, low(volt=12.0))   # back to the idle bus
    assert 'servo_v:0' not in keys(h.snapshot(102))


def test_servo_status_bits_are_named():
    h = Health()
    healthy(h, 100)
    h.inputs['low'] = (100, low(status=0b100100))
    snap = h.snapshot(100)
    assert snap['servos'][0]['flags'] == ['temperature', 'overload']
    assert keys(snap)['servo_s:0'] == 'warn'


def test_back_fault_and_calibration():
    h = Health()
    healthy(h, 100)
    h.inputs['low'] = (100, low(calibrated=False, fault=True))
    k = keys(h.snapshot(100))
    assert k['back:fault'] == 'bad' and k['back:cal'] == 'warn'


def test_memory_uses_available():
    h = Health()
    healthy(h, 100)
    assert keys(h.snapshot(100, {'available_gb': 3.0, 'swap_used_gb': 0}))['mem'] == 'warn'
    assert keys(h.snapshot(100, {'available_gb': 1.5, 'swap_used_gb': 5}))['mem'] == 'bad'
    assert keys(h.snapshot(100, {'available_gb': 1.5, 'swap_used_gb': 5}))['swap'] == 'warn'


def test_log_lines_fold_when_only_numbers_differ():
    h = Health()
    for i in range(5):
        h.log(100 + i, 40, 'master_low_status_node', f'CPU Temp WARNING: {70 + i}.1°C >= 70°C')
    h.log(106, 30, 'other', 'something else')
    ev = list(h.events)
    assert len(ev) == 2
    assert ev[0]['n'] == 5 and ev[0]['text'] == 'CPU Temp WARNING: 74.1°C >= 70°C'
    h.log(107, 40, 'master_low_status_node', 'CPU Temp WARNING: 75.0°C >= 70°C')
    assert list(h.events)[-1]['n'] == 6     # moved to the end, still one


def test_log_flood_is_counted_not_listed():
    h = Health()
    for i in range(50):
        h.log(100 + i * 0.1, 30, f'node{i}', 'x')
    assert len(h.events) == 30
    h.log(200, 30, 'late', 'y')
    texts = [e['text'] for e in h.events]
    assert texts[-2] == '20 more log lines not listed (too many)'
    assert texts[-1] == 'y'


def test_activity_order():
    h = Health()
    agent = {'task': {'what': 'bring a soda', 'stage': 'walking to kitchen'}}
    assert h.activity(False, 'ready', {}, agent, {'active': True}, {}, {}, None)['text'] == \
        'bring a soda: walking to kitchen'
    assert h.activity(False, 'ready', {'base': 'vr'}, agent, {}, {}, {}, 'RECORDING')['text'] == \
        'VR teleop (recording)'
    assert h.activity(True, 'ready', {'base': 'vr'}, agent, {}, {}, {}, None)['kind'] == 'estop'
    assert h.activity(False, 'ready', {'head': 'tool', 'eyes': 'tool'}, {}, {}, {}, {},
                      None)['text'] == 'Servo Tool has the head, eyes'
    assert h.activity(False, 'ready', {}, {'speaking': True}, {}, {}, {}, None)['text'] == \
        'Talking'


def test_groot_status_is_a_python_literal():
    st = literal(str({'state': 'RUNNING', 'active': True, 'task': 'pick', 'zmq': {}}))
    h = Health()
    healthy(h, 100, hw='running', init='done', groot='running')
    h.put('groot', {'active': False}, 100)
    h.put('groot', st, 101)
    snap = h.snapshot(101)
    assert snap['groot']['active'] is True
    assert snap['events'][-1]['text'] == 'GR00T started: pick'
    assert snap['activity']['text'] == 'GR00T: pick'


def test_old_takeover_replayed_is_not_news():
    h = Health()
    h.put('takeover', {'stamp_ns': 50e9, 'task': 'pick', 'takeover_s': 3.0}, 1000)
    assert not h.events
    h.put('takeover', {'stamp_ns': 999e9, 'task': 'pick', 'takeover_s': 4.0}, 1000)
    assert list(h.events)[-1]['text'] == 'VR takeover at 4 s of "pick"'


def test_agent_task_start_and_recent_end():
    h = Health()
    h.put('agent', {'stamp': 100, 'recent': [{'ago_s': 200, 'text': 'old news'}]}, 100)
    assert not h.events
    h.put('agent', {'stamp': 101, 'task': {'what': 'come here', 'origin': 'Alan waved'}}, 101)
    h.put('agent', {'stamp': 110, 'recent': [{'ago_s': 200, 'text': 'old news'},
                                             {'ago_s': 1, 'text': 'came over to Alan'}]}, 110)
    assert [e['text'] for e in h.events] == ['started come here (because Alan waved)',
                                             'came over to Alan']


def test_meminfo(tmp_path):
    p = tmp_path / 'meminfo'
    p.write_text('MemTotal:       64259740 kB\nMemFree:         9306112 kB\n'
                 'MemAvailable:   23229440 kB\nSwapTotal:       8388604 kB\n'
                 'SwapFree:        6103388 kB\n')
    m = read_meminfo(str(p))
    assert m['available_gb'] == 22.2 and m['swap_used_gb'] == 2.2
    assert read_meminfo(str(tmp_path / 'nope')) is None
