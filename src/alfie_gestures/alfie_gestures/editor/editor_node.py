"""
gesture_editor — the backend of the Gesture Editor panel in Foxglove.

    alfie start gesture_editor     # or the Alfie Services panel; then add the panel

It runs as the alfie@gesture_editor user service (by hand, with that stopped:
``ros2 run alfie_gestures gesture_editor``). It serves no page: the front end is the Gesture Editor panel of alfie_foxglove_extension,
which talks to this node's HTTP API (port 7890, or https://<robot>:8082/gestures
through the nginx proxy) and finds it through ``urls_topic`` over the bridge.

The panel has the clip library, a 3D view of Alfie posed from the URDF meshes
(served here), a timeline with one lane per track (arms, head, back, eyes) and
the keyframe's joint values. Every edit is planned and checked here, by the
same code the gesture node runs (alfie_gestures.trajectory), and the problems
are marked on the timeline: joint limits, speeds, collisions with the body,
the arms touching, the floor.

Clips are saved to the clip library (the source tree's clips/), where the
gesture node reads them on the next play: no rebuild, no restart.

On the robot
  The editor drives the robot as the command_mux source ``editor`` (priority
  105: above VR and everything autonomous, below servotool and robot_init),
  and only after "Take control". It publishes nothing otherwise.
  * Pose: move the robot to the selected key (or the playhead) and hold it.
  * Play: play the clip from where the robot is, ending at rest.
  * Limp: torque one arm off at once, to pose it by hand; "From robot" then
    copies the measured pose into the key.
  * Release: everything goes to its rest posture, then limp.
  Operator deadman: the panel heartbeats; after ``control_timeout`` without
  one, the editor releases (goes to rest, then limp) as if Release was pressed.
  E-stop is on the panel; its reset needs a deliberate click.

  While the editor holds control or moves the robot it publishes
  gesture/editor/alive, which keeps the gesture node from changing the arms'
  idle posture under a hand-posed arm. An open panel alone doesn't.

Lazy
  It runs as the alfie@gesture_editor service and costs next to nothing until
  a panel uses it: the robot-state subscriptions and the 50 Hz tick exist only
  while a panel is around (any request, or an open state stream), and go
  ``idle_after_s`` after the last one, once nothing is held.

Parameters
  port (7890), host (0.0.0.0), control_timeout (1.5 s), clips_dir,
  idle_after_s (30 s)
  allowed_origins   web origins allowed to call the API cross-origin, i.e. the
                    Foxglove app (default https://app.foxglove.dev; the desktop
                    app's origin is logged when refused, add it here)
  urls_topic        where the node advertises its URLs (std_msgs/String, JSON
                    {"urls": [...]}, latched; default /alfie/gesture_editor/urls)
"""
import json
import os
import socket
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from alfie_msgs.msg import RobotLowState

from alfie_gestures import clip as C
from alfie_gestures import model as M
from alfie_gestures import trajectory as T
from alfie_gestures.editor.http_server import EditorServer
from alfie_gestures.geometry import Collider
from alfie_gestures.library import Library
from alfie_gestures.performer import Performer, SourceWatch

HIGHER = {t: ['init', 'tool'] for t in M.TRACKS}
PREVIEW_DT = 0.04


class EditorBridge:
    """Everything the HTTP handlers call. Thread-safe."""

    def __init__(self, node, clips_dir, control_timeout, idle_after=30.0):
        self.node = node
        self.log = node.get_logger()
        self.lock = threading.RLock()
        self.robot = M.Robot()
        base = T.Postures()
        safe = [dict({a: base.poses[n][a][None] for a in M.ARMS}, back=np.array([[0.34]]))
                for n in base.names()]
        self.collider = Collider(self.robot, safe_poses=safe)
        self.postures = T.Postures(collider=self.collider)
        self.library = Library(clips_dir or None)
        self.mesh_dir = M.mesh_dir(self.robot.urdf_path)
        self.perf = Performer(node, 'editor', self.robot, self.postures, self.collider,
                              check_stride=2)
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self._be, self._latched = be, latched
        self.watch = SourceWatch(node, {}, be)      # the real one only while awake
        self.estop_pub = node.create_publisher(Empty, 'estop', latched)
        self.estop_reset = node.create_client(Trigger, 'estop_reset')
        self.alive_pub = node.create_publisher(Empty, 'gesture/editor/alive', be)
        self.estopped = False
        self.control = False
        self.control_timeout = control_timeout
        self.last_heartbeat = 0.0
        self.streams = 0
        self.message = ''
        # Lazy: the editor runs as a service (alfie@gesture_editor) but watches
        # nothing until a panel uses it. Any request or open state stream
        # counts (client_seen); `idle_after` s after the last one, holding
        # nothing, the robot-state subscriptions and the 50 Hz tick go again.
        self.idle_after = idle_after
        self.awake = False
        self.last_client = 0.0
        self._subs = []
        self._tick_timer = None
        self._wake_gc = node.create_guard_condition(self._wake)
        node.create_timer(0.5, self._slow_tick)

    # --- laziness ----------------------------------------------------------------

    def client_seen(self):
        """A client is here: any request, or a state stream's tick."""
        self.last_client = time.monotonic()
        if not self.awake:
            self._wake_gc.trigger()

    def _wake(self):
        with self.lock:
            if self.awake:
                return
            node, be = self.node, self._be
            self.watch = SourceWatch(node, HIGHER, be)
            self._subs = [
                node.create_subscription(RobotLowState, 'robotlowstate', self.perf.on_low, be),
                node.create_subscription(Bool, 'estop_state', self._on_estop, self._latched),
            ]
            self._tick_timer = node.create_timer(0.02, self._tick)
            self.awake = True
        self.log.info('gesture editor: panel connected, watching the robot')

    def _sleep(self):
        node = self.node
        self.watch.destroy(node)
        self.watch = SourceWatch(node, {}, self._be)
        for sub in self._subs:
            node.destroy_subscription(sub)
        self._subs = []
        if self._tick_timer is not None:
            self._tick_timer.cancel()
            node.destroy_timer(self._tick_timer)
            self._tick_timer = None
        self.perf.low = None                # stale by the next wake
        self.estopped = False
        self.awake = False
        self.log.info(f'gesture editor: no panel for {self.idle_after:.0f} s, asleep')

    # --- ROS side ----------------------------------------------------------------

    def _on_estop(self, msg):
        with self.lock:
            self.estopped = bool(msg.data)
            if self.estopped and self.perf.busy():
                self.perf.drop('e-stop')

    def _tick(self):
        with self.lock:
            if self.estopped:
                return
            for track in list(self.perf.lanes):
                busy = self.watch.fresh(track, 0.1)
                if busy:
                    self.perf.preempted(track, ', '.join(busy))
                    self._say(f'{track} taken by {", ".join(busy)}')
            self.perf.tick()
            self.perf.events.clear()

    def _slow_tick(self):
        with self.lock:
            # Tell the gesture node to leave the idle postures alone only while
            # the editor holds the robot or moves it, not merely while a panel
            # is open (a Foxglove layout left open would freeze them).
            if self.control or self.perf.busy():
                self.alive_pub.publish(Empty())
            if self.control and time.monotonic() - self.last_heartbeat > self.control_timeout:
                self._say('deadman: no heartbeat from the panel, released (going to rest)')
                self.log.warn('gesture editor: operator heartbeat lost, releasing')
                self._release()
            if (self.awake and not self.control and not self.perf.busy()
                    and time.monotonic() - self.last_client > self.idle_after):
                self._sleep()

    def _say(self, text):
        self.message = text

    # --- describe ----------------------------------------------------------------

    def meta(self):
        return {
            'tree': self.robot.tree_json(),
            'tracks': list(M.TRACKS),
            'joints': {t: list(j) for t, j in M.TRACK_JOINTS.items()},
            'max_speed': {t: (v if np.isfinite(v) else None) for t, v in M.MAX_SPEED.items()},
            'postures': {n: {a: p[a].tolist() for a in M.ARMS} for n, p in self.postures.poses.items()},
            'min_back': self.postures.min_back,
            'eases': list(C.EASES),
            'ends': list(C.ENDS),
            'relative_default': C.DEFAULT_RELATIVE,
            'clips_dir': self.library.dir,
            'writable': os.access(self.library.dir, os.W_OK),
        }

    def snapshot(self):
        with self.lock:
            m = self.perf.measured()
            busy = {t: self.watch.fresh(t, 0.5) for t in M.TRACKS}
            return {
                'live': {k: v.round(4).tolist() for k, v in m.items()} if m else None,
                'torqued': {a: self.perf.torqued(a) for a in M.ARMS} if m else {},
                'postures': {a: self.postures.classify(a, m[a]) for a in M.ARMS} if m else {},
                'estop': self.estopped,
                'control': self.control,
                'lanes': {t: ln.name + (' (hold)' if ln.hold else '') for t, ln in self.perf.lanes.items()},
                'busy': {t: s for t, s in busy.items() if s},
                'message': self.message,
            }

    def mesh_path(self, name):
        name = os.path.basename(name)
        p = os.path.join(self.mesh_dir, name)
        return p if name.endswith('.obj') and os.path.isfile(p) else None

    # --- library -----------------------------------------------------------------

    def clips(self):
        good, bad = self.library.all()
        out = [{'name': n, 'description': c['description'], 'tags': c['tags'],
                'spoken': c['spoken'], 'length': C.length(c),
                'tracks': list(c['tracks'])} for n, c in good.items()]
        out += [{'name': n, 'error': e} for n, e in bad.items()]
        return sorted(out, key=lambda c: c['name'])

    def clip(self, name):
        try:
            return {'ok': True, 'clip': self.library.get(name)}
        except KeyError:
            return {'ok': False, 'error': f'no clip {name}'}
        except C.ClipError as e:
            return {'ok': False, 'error': str(e)}

    def save(self, payload):
        try:
            c = self.library.save(payload.get('clip') or {})
        except C.ClipError as e:
            return {'ok': False, 'error': str(e)}
        old = payload.get('old_name')
        if old and old != c['name'] and old in self.library.names():
            self.library.delete(old)
        self.log.info(f'gesture editor: saved {c["name"]}')
        return {'ok': True, 'clip': c}

    def delete(self, payload):
        name = payload.get('name') or ''
        try:
            self.library.delete(name)
        except C.ClipError as e:
            return {'ok': False, 'error': str(e)}
        self.log.info(f'gesture editor: deleted {name}')
        return {'ok': True}

    # --- planning ----------------------------------------------------------------

    def _start_pose(self, start, back=None):
        if start == 'live':
            with self.lock:
                cur = self.perf.current()
            if cur is None:
                raise ValueError('no live robot state')
            return cur
        if start not in self.postures.poses:
            raise ValueError(f'unknown start {start!r}')
        pose = {a: self.postures.poses[start][a].copy() for a in M.ARMS}
        pose['head'] = np.zeros(3)
        pose['back'] = np.array([0.34 if back is None else float(back)])
        pose['eyes'] = np.array([1.0, 1.0])
        return pose

    def plan(self, payload):
        try:
            clip = C.normalize(payload.get('clip') or {})
            if payload.get('mirror'):
                clip = C.mirrored(clip)
            start = self._start_pose(payload.get('start', 'folded'), payload.get('back'))
        except (C.ClipError, ValueError) as e:
            return {'ok': False, 'error': str(e)}
        t0 = time.monotonic()
        p = T.build(clip, start, self.robot, self.postures,
                    speed=float(payload.get('speed') or 1.0), dt=PREVIEW_DT)
        T.check(p, self.robot, self.collider, start, stride=1)
        out = p.to_json()
        out['ok'] = True
        out['start_pose'] = {k: np.asarray(v).round(5).tolist() for k, v in start.items()}
        out['ms'] = round((time.monotonic() - t0) * 1000)
        return out

    # --- robot -------------------------------------------------------------------

    def heartbeat(self):
        with self.lock:
            self.last_heartbeat = time.monotonic()
        return {'ok': True}

    def _need_control(self):
        if self.estopped:
            return 'the e-stop is on'
        if not self.control:
            return 'take control first'
        if self.perf.measured() is None:
            return 'no live robot state'
        return None

    def _release(self):
        self.control = False
        self.perf.stop(why='released')
        # a held pose has no end posture: send it home explicitly
        for ln in list(self.perf.lanes.values()):
            ln.hold = False

    def robot_action(self, payload):
        action = payload.get('action')
        with self.lock:
            self.last_heartbeat = time.monotonic()
            if action == 'take':
                if self.estopped:
                    return {'ok': False, 'error': 'the e-stop is on'}
                self.control = True
                self._say('control taken: nothing moves until you pose or play')
                return {'ok': True}
            if action == 'release':
                self._release()
                self._say('released: going to rest, then limp')
                return {'ok': True}
            if action == 'estop':
                self.estop_pub.publish(Empty())
                return {'ok': True}
            if action == 'estop_reset':
                if not self.estop_reset.service_is_ready():
                    return {'ok': False, 'error': 'estop_reset service not available'}
                self.estop_reset.call_async(Trigger.Request())
                self.control = False
                return {'ok': True}
            if action == 'stop':
                self.perf.stop(why='stopped')
                for ln in self.perf.lanes.values():
                    ln.hold = False
                return {'ok': True}
            why = self._need_control()
            if why:
                return {'ok': False, 'error': why}
            busy = {t: self.watch.fresh(t, 0.5) for t in M.TRACKS}
            if action == 'limp':
                track = payload.get('track')
                if track not in M.ARMS:
                    return {'ok': False, 'error': 'limp is for an arm'}
                self.perf.release(track)
                self._say(f'{track.replace("_", " ")} limp: pose it by hand, then "From robot"')
                return {'ok': True}
            if action == 'pose':
                return self._pose(payload, busy)
            if action == 'play':
                return self._play(payload, busy)
        return {'ok': False, 'error': f'unknown action {action!r}'}

    def _pose(self, payload, busy):
        pose = payload.get('pose') or {}
        targets = {}
        for track, v in pose.items():
            if track not in M.TRACKS or v is None:
                continue
            v = np.asarray(v, float).reshape(-1)
            if len(v) != M.TRACK_SIZE[track]:
                return {'ok': False, 'error': f'{track}: {M.TRACK_SIZE[track]} values'}
            if busy.get(track):
                return {'ok': False, 'error': f'{track} is held by {", ".join(busy[track])}'}
            targets[track] = self.robot.clamp(track, v)
        if not targets:
            return {'ok': False, 'error': 'nothing to pose'}
        cur = self.perf.current()
        plan = T.move_to(cur, targets, self.robot, speeds=T.LEAD_SPEED, minimum=0.3,
                         name='pose')
        T.check(plan, self.robot, self.collider, cur, stride=2)
        bad = T.blocking(plan.issues)
        if bad and not payload.get('force'):
            return {'ok': False, 'error': f'refused: {bad[0]["what"]}', 'issues': bad}
        self.perf.start(plan, name='pose', hold=True)
        self._say(f'posing {", ".join(targets)} ({plan.duration:.1f} s), holding')
        return {'ok': True, 'duration': plan.duration}

    def _play(self, payload, busy):
        try:
            clip = C.normalize(payload.get('clip') or {})
        except C.ClipError as e:
            return {'ok': False, 'error': str(e)}
        if payload.get('mirror'):
            clip = C.mirrored(clip)
        for track in clip['tracks']:
            if busy.get(track):
                return {'ok': False, 'error': f'{track} is held by {", ".join(busy[track])}'}
        cur = self.perf.current()
        plan = self.perf.plan_clip(clip, cur, speed=float(payload.get('speed') or 1.0))
        bad = T.blocking(plan.issues)
        if bad:
            return {'ok': False, 'error': f'refused: {bad[0]["what"]} at {bad[0]["t0"]:.2f} s',
                    'issues': bad}
        self.perf.start(plan, name=clip['name'])
        self._say(f'playing {clip["name"]} ({plan.duration:.1f} s), then rest')
        return {'ok': True, 'duration': plan.duration,
                'plan': plan.to_json(stride=2)}


def _lan_address():
    """The address other machines reach this one at (no packet is sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.255.255.255', 1))
            return s.getsockname()[0]
    except OSError:
        return None


def _urls(host, port):
    """URLs the API can be reached at, best first (as servotool's)."""
    if host not in ('0.0.0.0', '::', ''):
        return [f'http://{host}:{port}/']
    urls = []
    lan = _lan_address()
    if lan:
        urls.append(f'http://{lan}:{port}/')
    hostname = socket.gethostname()
    if hostname and hostname != 'localhost':
        urls.append(f'http://{hostname}.local:{port}/')
    urls.append(f'http://127.0.0.1:{port}/')
    return urls


def main(args=None):
    rclpy.init(args=args)
    node = Node('gesture_editor', namespace='alfie')
    port = int(node.declare_parameter('port', 7890).value)
    host = str(node.declare_parameter('host', '0.0.0.0').value)
    timeout = float(node.declare_parameter('control_timeout', 1.5).value)
    clips_dir = str(node.declare_parameter('clips_dir', '').value)
    idle_after = float(node.declare_parameter('idle_after_s', 30.0).value)
    allowed_origins = list(node.declare_parameter(
        'allowed_origins', ['https://app.foxglove.dev']).value)
    urls_topic = str(node.declare_parameter('urls_topic', '/alfie/gesture_editor/urls').value)
    bridge = EditorBridge(node, clips_dir, timeout, idle_after)
    server = EditorServer(host, port, bridge, logger=node.get_logger(),
                          allowed_origins=allowed_origins)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    urls = _urls(host, port)
    node.get_logger().info(f'gesture editor: clips in {bridge.library.dir}; API at '
                           + '  '.join(urls) + ' for the Foxglove Gesture Editor panel')
    # The panel can't see which address Foxglove used to reach the bridge, so
    # the robot tells it, over the bridge. Latched for late joiners, and
    # repeated in case the bridge subscribed with volatile durability.
    urls_pub = node.create_publisher(
        String, urls_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    urls_msg = String(data=json.dumps({'urls': urls}))
    urls_pub.publish(urls_msg)
    node.create_timer(5.0, lambda: urls_pub.publish(urls_msg))
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Closing with an arm up: take everything to rest before letting go,
        # ticking by hand (the executor has stopped), for at most 6 s.
        with bridge.lock:
            if bridge.perf.busy() and not bridge.estopped:
                bridge._release()
        end = time.monotonic() + 6.0
        while bridge.perf.busy() and time.monotonic() < end and rclpy.ok():
            bridge._tick()
            time.sleep(0.02)
        server.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
