"""map_filter's side of the Map Editor's rooms and zones: save, go, tell the panel."""
import json
import math

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from std_msgs.msg import String

from alfie_nav import keepout
from alfie_nav.map_filter_node import MapFilter

ROOM = {'name': 'The Kitchen', 'points': [[5, 5], [9, 5], [9, 9], [5, 9]], 'spot': None}
ZONE = {'name': 'stairs', 'points': [[1, 7], [2, 7], [2, 8], [1, 8]]}


class Tf:
    def lookup_transform(self, *a, **kw):
        from geometry_msgs.msg import TransformStamped
        t = TransformStamped()
        t.transform.translation.x = t.transform.translation.y = 1.0
        t.transform.rotation.w = 1.0
        return t


class At(Tf):
    """He stands at (x, y)."""

    def __init__(self, x, y):
        self.x, self.y = x, y

    def lookup_transform(self, *a, **kw):
        t = super().lookup_transform()
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        return t


class Cancel:
    def __init__(self):
        self.sent = []

    def service_is_ready(self):
        return True

    def call_async(self, req):
        self.sent.append(req)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)

    def get_subscription_count(self):
        return 0


def floor(block=None):
    """10 x 10 m of open floor with walls round it."""
    g = np.zeros((200, 200), np.int8)
    g[0], g[-1], g[:, 0], g[:, -1] = 100, 100, 100, 100
    if block is not None:
        g[block] = 100
    m = OccupancyGrid()
    m.info.width = m.info.height = 200
    m.info.resolution = 0.05
    m.info.origin.orientation.w = 1.0
    m.data = g.ravel().tolist()
    return m


@pytest.fixture
def node(tmp_path):
    rclpy.init(args=['--ros-args', '-p', 'map:=t', '-p', f'map_dir:={tmp_path}'], domain_id=78)
    n = MapFilter(buffer=Tf())
    n.state_pub, n.reply_pub, n.goal_pub = Pub(), Pub(), Pub()
    n._on_map(floor())
    yield n
    n.destroy_node()
    rclpy.shutdown()


def ask(node, **req):
    node._on_request(String(data=json.dumps({'id': '1', **req})))
    return json.loads(node.reply_pub.sent[-1].data)


def state(node):
    return json.loads(node.state_pub.sent[-1].data)['areas']


def test_saved_rooms_and_zones_come_back(node):
    assert ask(node, action='save_areas', rooms=[ROOM], zones=[ZONE])['ok']
    s = state(node)
    assert [r['name'] for r in s['rooms']] == ['kitchen'] and s['zones'][0]['name'] == 'stairs'
    assert s['warnings'] == []
    r = ask(node, action='save_areas', rooms=[], zones=[], rooms_rev=0, zones_rev=s['zones_rev'])
    assert not r['ok'] and 'changed on the robot' in r['error']


def test_several_names_reach_the_panel_as_one_and_any_of_them_goes(node):
    assert ask(node, action='save_areas', rooms=[{**ROOM, 'name': 'Family Room,the den'}],
               zones=[])['ok']
    r, = state(node)['rooms']
    assert r['name'] == 'family room, den' and set(r) == {'name', 'points', 'spot'}
    assert ask(node, action='save_areas', rooms=[r], zones=[])['ok']      # and back
    assert state(node)['rooms'][0]['name'] == 'family room, den'
    for name in ('den', 'family room', 'family room, den'):
        assert ask(node, action='go', room=name)['ok']
    assert 'no room called' in ask(node, action='go', room='')['error']


def test_a_bad_zone_saves_no_rooms_either(node):
    r = ask(node, action='save_areas', rooms=[ROOM], zones=[{**ZONE, 'name': ''}])
    assert not r['ok'] and 'no name' in r['error'] and node.rooms.rooms() == {}


def test_a_zone_added_by_voice_reaches_the_panel_whoever_reads_it_first(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[ZONE])
    other = keepout.ZoneStore(node.zones.path)
    other.replace({**other.zones(), 'litter box': [[3, 3], [4, 3], [4, 4]]})
    assert 'litter box' in node.zones.zones()        # something else read the file
    sent = len(node.state_pub.sent)
    node._check_file()
    assert 'litter box' in [z['name'] for z in state(node)['zones']]
    node._check_file()
    assert len(node.state_pub.sent) == sent + 1      # told once


def test_go_stands_inside_the_room(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[])
    r = ask(node, action='go', room='the kitchen')
    p = node.goal_pub.sent[0].pose.position
    assert r['ok'] and 5 < p.x < 9 and 5 < p.y < 9
    assert r['goal'][:2] == [pytest.approx(p.x, abs=1e-3), pytest.approx(p.y, abs=1e-3)]


def test_go_is_refused_with_the_reason(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[])
    assert 'no room called' in ask(node, action='go', room='attic')['error']
    node.why_not_go = lambda: 'he is being carried'
    assert ask(node, action='go', room='kitchen')['error'] == 'he is being carried'
    node.why_not_go = lambda: None
    ask(node, action='save_areas', rooms=[ROOM], zones=[{**ZONE, 'points': ROOM['points']}])
    assert 'nowhere to stand' in ask(node, action='go', room='kitchen')['error']
    assert node.goal_pub.sent == []


def test_a_walled_off_room_is_refused(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[])
    node._on_map(floor(block=(slice(80, 84), slice(None))))     # a wall right across
    assert 'nowhere to stand' in ask(node, action='go', room='kitchen')['error']


def test_a_rebuilt_map_warns_and_sends_him_nowhere(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[ZONE])
    other = floor()
    other.info.width, other.info.height = 100, 400
    other.info.origin.position.x = -math.pi
    other.data = np.where(np.random.default_rng(0).random(40000) < .2, 100, 0).tolist()
    node._on_map(other)
    w = ' '.join(state(node)['warnings'])
    assert 'rooms' in w and 'still in force' in w
    assert 'rebuilt' in ask(node, action='go', room='kitchen')['error']


def test_localize_needs_a_localizer(node):
    assert not ask(node, action='localize')['ok']
    asked = []
    node.localize = lambda: asked.append(1)
    assert ask(node, action='localize')['ok'] and asked


# --- a Go under way -------------------------------------------------------------------

def status(node, *goals):
    """What Nav2 says of its goals: (id byte, status, seconds after the Go)."""
    m = GoalStatusArray()
    for uid, st, after in goals:
        g = GoalStatus()
        g.goal_info.goal_id.uuid = [uid] * 16
        ns = node.trip['sent'] + int(after * 1e9)
        g.goal_info.stamp.sec, g.goal_info.stamp.nanosec = divmod(ns, 1_000_000_000)
        g.status = st
        m.status_list.append(g)
    node._on_trip_status(m)


def feedback(node, uid, left):
    m = NavigateToPose.Impl.FeedbackMessage()
    m.goal_id.uuid = [uid] * 16
    m.feedback.distance_remaining = left
    node._on_trip_feedback(m)


def set_off(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[])
    node.cancel_clis = [Cancel()]
    assert ask(node, action='go', room='kitchen')['ok']
    status(node, (9, GoalStatus.STATUS_SUCCEEDED, -60), (1, GoalStatus.STATUS_EXECUTING, .1))
    feedback(node, 1, 6.0)
    feedback(node, 9, 1.0)                        # some other goal's
    assert node.trip['id'] == bytes([1] * 16) and node.trip['progress'].best == 6.0


def wait(node, seconds):
    node.trip['progress'].since -= seconds


def test_a_go_that_gets_nowhere_is_cancelled_and_said(node):
    set_off(node)
    wait(node, 30)
    node._check_trip()
    assert node.trip is not None and node.cancel_clis[0].sent == []
    wait(node, 40)
    node._check_trip()
    (req,) = node.cancel_clis[0].sent
    assert bytes(req.goal_info.goal_id.uuid) == bytes([1] * 16)        # this goal only
    assert node.trip is None and node.trip_subs == []
    assert "couldn't get to the kitchen" in state(node)['warnings'][0]
    assert ask(node, action='go', room='kitchen')['ok'] and state(node)['warnings'] == []


def test_stuck_in_the_room_is_arrived(node):
    set_off(node)
    node.buffer = At(5.5, 5.5)
    wait(node, 70)
    node._check_trip()
    assert len(node.cancel_clis[0].sent) == 1 and node.trip is None
    assert state(node)['warnings'] == []


@pytest.mark.parametrize('goals, said', [
    ([(1, GoalStatus.STATUS_SUCCEEDED, .1)], False),
    ([(1, GoalStatus.STATUS_CANCELED, .1)], False),
    ([(1, GoalStatus.STATUS_ABORTED, .1)], True),
    # sent elsewhere meanwhile (by voice): Nav2 aborts this one for that
    ([(1, GoalStatus.STATUS_ABORTED, .1), (2, GoalStatus.STATUS_EXECUTING, 5)], False)])
def test_how_a_go_ends(node, goals, said):
    set_off(node)
    status(node, *goals)
    node._check_trip()
    assert node.trip is None and node.cancel_clis[0].sent == []
    assert bool(state(node)['warnings']) == said


def test_stop_ends_the_watching(node):
    set_off(node)
    ask(node, action='stop')
    assert node.trip is None and len(node.cancel_clis[0].sent) == 1


def test_nobody_took_the_goal(node):
    ask(node, action='save_areas', rooms=[ROOM], zones=[])
    ask(node, action='go', room='kitchen')
    node._check_trip()
    assert node.trip is not None
    node.trip['t0'] -= 20
    node._check_trip()
    assert "didn't set off" in state(node)['warnings'][0]
