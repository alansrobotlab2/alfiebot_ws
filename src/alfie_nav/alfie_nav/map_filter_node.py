#!/usr/bin/env python3
"""
map_filter: RTAB-Map's 2D grid, cleaned for the planner.

Subscribes to ``map`` (RTAB-Map's grid, /alfie/nav/map in the nav namespace)
and publishes ``map_planning`` (latched): specks removed and the hand edits of
``~/alfie_maps/<map>.mapedits.json`` applied (mapedit.py). Nav2's global
costmap static layer reads that instead of the raw grid. The database is never
touched; whenever RTAB-Map republishes its grid, the edits go on again.

The panel also draws the rooms (rooms.py) and the no-go zones (keepout.py; the
guard puts them in Nav2's mask), and sends Alfie to a room.

The Foxglove Map Editor panel talks to it over the bridge, std_msgs/String JSON:

  map_editor/state    latched, on change: the edits, speck size, soft value,
                      the grid's geometry, warnings, and ``areas``: {"rooms":
                      [{"name", "points", "spot"}], "zones": [{"name",
                      "points"}], "rooms_rev", "zones_rev", "warnings"};
                      a room's "name" may be several: "family room, den"
  map_editor/request  {"id", "action": "save", "edits": [...],
                       "speck_max_cells": n, "base_rev": rev}
                      {"id", "action": "save_areas", "rooms": [...], "zones":
                       [...], "rooms_rev", "zones_rev"} (the revs loaded)
                      {"id", "action": "go", "room": name}: a Nav2 goal in the
                       room (rooms.arrive), on ``goal_pose``. It is cancelled
                       when he stops getting closer (progress.py); if he is not
                       in the room then, ``areas`` has a warning that says so
                      {"id", "action": "stop"}: every Nav2 goal cancelled
                      {"id", "action": "localize"}: the localizer checks where
                       he is (its answer is on ``localization``)
  map_editor/reply    {"id", "ok", "error"?, "rev"?, "goal"?: [x, y, yaw]}
  map_editor/pose     geometry_msgs/PoseStamped, map -> base_footprint at
                      ``pose_rate_hz``, only while someone subscribes

Idle it does nothing but look at the edits file's timestamp once a second (an
edit by hand is picked up) and count the pose topic's subscribers.

It runs inside nav_helpers (sharing guard's TF buffer); ``ros2 run alfie_nav
map_filter`` runs it on its own.
"""
import array
import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from alfie_nav import keepout as ko
from alfie_nav import mapedit as me
from alfie_nav import rooms as rm
from alfie_nav.progress import Progress

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
TAKEN_S = 15.0       # Nav2 has this long to take a goal


class MapFilter(Node):
    def __init__(self, buffer=None):
        super().__init__('map_filter')
        p = self.declare_parameter
        self.map_name = p('map', 'home').value
        map_dir = p('map_dir', '~/alfie_maps').value
        default_speck = int(p('speck_max_cells', 0).value)
        self.soft_value = int(p('soft_value', me.SOFT_VALUE).value)
        self.occupied = int(p('occupied_threshold', me.OCCUPIED).value)
        self.base = p('base_frame', 'base_footprint').value
        pose_rate = float(p('pose_rate_hz', 2.0).value)

        self.store = me.EditStore(me.edits_path(self.map_name, map_dir), default_speck)
        self.rooms = rm.RoomStore(rm.map_path(self.map_name, map_dir))
        self.zones = ko.ZoneStore(ko.map_path(self.map_name, map_dir))
        self.area_warnings = []
        self.areas_said = None      # _areas_rev() as last published
        self.planning = None        # (data int8 HxW, origin, res) last published
        # nav_helpers sets this: () -> why he can't be sent anywhere, or None
        self.why_not_go = lambda: None
        self.localize = None        # ... and this: () has the localizer check now
        self.raw = None             # (data int8 HxW, origin, res, msg)
        self.last_out = None        # (bytes, info tuple) last published
        self.applied = True
        self.warnings = []
        self.stats = {}

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.out_pub = self.create_publisher(OccupancyGrid, 'map_planning', latched)
        self.state_pub = self.create_publisher(String, 'map_editor/state', latched)
        self.reply_pub = self.create_publisher(String, 'map_editor/reply', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'map_editor/pose', 1)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)
        self.create_subscription(String, 'map_editor/request', self._on_request, 10)
        self.latched = latched
        self.create_timer(1.0, self._check_file)
        self.trip, self.trip_subs = None, []     # the Go under way (_watch_trip)
        self.trip_warning = None                 # how the last one failed
        self.create_timer(1.0, self._check_trip)
        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 1)
        self.cancel_clis = [self.create_client(CancelGoal, f'{action}/_action/cancel_goal')
                            for action in ('navigate_to_pose', 'navigate_through_poses')]

        # nav_helpers shares guard's buffer. On its own the node only listens to
        # TF while a panel wants the pose: a Python listener costs ~10 % of a core.
        self.buffer, self.listener, self._own_buffer = buffer, None, buffer is None
        if pose_rate > 0:
            self.create_timer(1.0 / pose_rate, self._publish_pose)

        if self.store.error:
            self.get_logger().error(f'map_filter: {self.store.error}')
        self.get_logger().info(
            f'map_filter: map {self.map_name!r}, {len(self.store.doc["edits"])} edit(s), '
            f'speck filter {self.store.doc["speck_max_cells"]} cell(s) '
            f'({self.store.path}{"" if self.store.exists else ", not there yet"}); '
            f'rooms: {", ".join(sorted(self.rooms.rooms())) or "none drawn"}')
        self._publish_state()

    # --- the grid -------------------------------------------------------------------

    def _on_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        if abs(q.z) > 1e-6 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
            self.get_logger().warn('map_filter: the grid origin is rotated; edits assume it is not',
                                   throttle_duration_sec=60.0)
        data = np.frombuffer(msg.data, np.int8)
        if data.size != info.width * info.height:
            self.get_logger().error(f'map_filter: grid has {data.size} cells, not '
                                    f'{info.width}x{info.height}; ignored')
            return
        self.raw = (data.reshape(info.height, info.width),
                    (info.origin.position.x, info.origin.position.y), info.resolution, msg)
        self._update()

    def _update(self):
        """Filter the grid we have with the edits we have; publish what changed.
        Never raises: this node shares nav_helpers' executor with the guard,
        and an exception here would take the guard down with it."""
        try:
            self._update_unsafe()
        except Exception as e:   # noqa: BLE001
            self.get_logger().error(f'map_filter: update failed ({type(e).__name__}: {e}); '
                                    'keeping the last planning map', throttle_duration_sec=10.0)

    def _update_unsafe(self):
        if self.raw is None:
            self._publish_state()
            return
        raw, origin, res, msg = self.raw
        doc = self.store.doc
        t0 = time.monotonic()
        self.applied, self.warnings = me.check_basis(doc['basis'], raw, origin, res,
                                                     self.occupied)
        self._check_areas(raw, origin, res)
        edits = doc['edits'] if self.applied else []
        out, self.stats = me.apply(raw, origin, res, edits, doc['speck_max_cells'],
                                   self.soft_value, self.occupied)
        ms = (time.monotonic() - t0) * 1000
        for w in self.warnings:
            self.get_logger().warn(f'map_filter: {w}')
        if self.planning is None or self.planning[1:] != (origin, res) or \
                not np.array_equal(self.planning[0], out):
            self.planning = (out, origin, res)
        info = msg.info
        key = (out.tobytes(), (info.width, info.height, info.resolution,
                               info.origin.position.x, info.origin.position.y))
        if key != self.last_out:
            grid = OccupancyGrid()
            grid.header = msg.header
            grid.info = msg.info
            grid.data = array.array('b', key[0])
            self.out_pub.publish(grid)
            self.last_out = key
            self.get_logger().info(
                f'map_filter: published {info.width}x{info.height}: '
                f'{self.stats["speck_cells"]} speck cell(s) in {self.stats["specks"]} speck(s) '
                f'removed, {self.stats["edited_cells"]} cell(s) edited'
                f'{"" if self.applied else " (edits NOT applied)"} ({ms:.0f} ms)')
        self._publish_state()

    def _check_file(self):
        try:
            changed = self.store.reload()
        except Exception as e:   # noqa: BLE001 - see _update
            self.get_logger().error(f'map_filter: reading the edits failed ({e})',
                                    throttle_duration_sec=60.0)
            return
        if changed:
            if self.store.error:
                self.get_logger().error(f'map_filter: {self.store.error}; keeping the last edits')
            else:
                self.get_logger().info(f'map_filter: {self.store.path} changed (rev '
                                       f'{self.store.doc["rev"]})')
            self._update()
        self._check_area_files()

    # --- rooms and no-go zones ------------------------------------------------------

    def _check_area_files(self):
        """Pick up a zone the agent added, or a file edited by hand."""
        # Against what the panel was told, not reload()'s answer: whoever reads
        # a store first gets that one, and it may have been someone else.
        try:
            now = self._areas_rev()
        except Exception as e:   # noqa: BLE001 - see _update
            self.get_logger().error(f'map_filter: reading the rooms failed ({e})',
                                    throttle_duration_sec=60.0)
            return
        if now != self.areas_said:
            if self.rooms.error:
                self.get_logger().error(f'map_filter: {self.rooms.error}; keeping the last rooms')
            if self.raw is not None:
                self._check_areas(*self.raw[:3])
            self._publish_state()

    def _check_areas(self, raw, origin, res):
        """Warn when the rooms or zones were drawn on another map than this one."""
        was, self.area_warnings = self.area_warnings, []
        for what, saved, then in (
                ('rooms', self.rooms.doc()['basis'], 'they are not used'),
                ('no-go zones', self.zones.basis(), 'they are still in force, where they were')):
            ok, _ = me.check_basis(saved, raw, origin, res, self.occupied)
            if not ok:
                self.area_warnings.append(
                    f'the map was rebuilt since the {what} were drawn, so they are probably in '
                    f'the wrong place ({then}): check them and save again')
        if self.area_warnings != was:
            for w in self.area_warnings:
                self.get_logger().warn(f'map_filter: {w}')

    def _areas_rev(self):
        return self.rooms.doc()['rev'], self.rooms.doc()['saved'], self.rooms.error, \
            self.zones.rev()

    def _areas_state(self):
        return {
            # All its names in one, as typed in the panel and as it is saved.
            'rooms': [{'name': ', '.join(rm.all_names(n, r)), 'points': r['points'],
                       'spot': r['spot']} for n, r in sorted(self.rooms.rooms().items())],
            'zones': [{'name': n, 'points': [list(p) for p in v]}
                      for n, v in sorted(self.zones.zones().items())],
            'rooms_rev': self.rooms.doc()['rev'], 'zones_rev': self.zones.rev(),
            'warnings': self.area_warnings + ([self.trip_warning] if self.trip_warning else []),
            'error': self.rooms.error,
        }

    def _save_areas(self, req):
        """Both lists, or neither: everything is checked before the first write."""
        rooms, zones = req.get('rooms') or [], req.get('zones') or []
        rm.validate_areas(rooms, 'room')
        outlines = {n: z['points'] for n, z in rm.validate_areas(zones, 'no-go zone').items()}
        if req.get('zones_rev') not in (None, self.zones.rev()):
            raise ValueError('the no-go zones changed on the robot since you loaded them; '
                             'revert to see them')
        basis = None
        if self.raw is not None:
            raw, origin, res, _ = self.raw
            basis = me.basis(raw, origin, res, self.occupied)
        rev = self.rooms.save(rooms, basis, req.get('rooms_rev'))
        if outlines or self.zones.zones():
            self.zones.replace(outlines, basis, req.get('zones_rev'))
        self.get_logger().info(
            f'map_filter: saved {len(rooms)} room(s) ({", ".join(sorted(self.rooms.rooms()))}) '
            f'and {len(outlines)} no-go zone(s) ({", ".join(sorted(outlines))})')
        if self.raw is not None:
            self._check_areas(*self.raw[:3])
        self._publish_state()
        return {'rev': rev}

    def _go(self, name):
        """Send Alfie to a room: a goal on Nav2's goal_pose topic."""
        rooms = self.rooms.rooms()
        key = rm.called(rooms).get(next(iter(rm.split_names(name)), ''))
        if key is None:
            raise ValueError(f'no room called "{name}" is saved on the robot')
        if self.planning is None:
            raise ValueError('there is no planning map yet')
        if any('rooms' in w for w in self.area_warnings):
            raise ValueError('the map was rebuilt since the rooms were drawn')
        why = self.why_not_go()
        if why:
            raise ValueError(why)
        robot = self._pose()
        if robot is None:
            raise ValueError("he doesn't know where he is on the map")
        spots = rm.arrive(*self.planning, rooms[key]['points'], self.zones.zones(), robot,
                          rooms[key]['spot'])
        if not spots:
            raise ValueError(f'there is nowhere to stand in the {key} that he can get to '
                             '(walls, furniture or a no-go zone in the way)')
        x, y, yaw = spots[0]
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._watch_trip(key)
        self.goal_pub.publish(msg)
        self.get_logger().info(f'map_filter: sent to the {key} at ({x:.2f}, {y:.2f}) '
                               'from the Map Editor')
        return {'goal': [round(x, 3), round(y, 3), round(yaw, 3)]}

    def _pose(self):
        """His (x, y, yaw) on the map, or None."""
        try:
            tf = self.buffer.lookup_transform('map', self.base, Time())
        except Exception:   # noqa: BLE001 - no buffer, no TF yet, not localized
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # --- a Go under way -------------------------------------------------------------

    def _watch_trip(self, room):
        """Follow the goal about to be sent. Nav2 takes it from a topic, so it
        is known by being newer than now. The action's topics are subscribed to
        only meanwhile: its feedback comes at 100 Hz."""
        self._end_trip()
        self.trip = {'room': room, 'sent': self.get_clock().now().nanoseconds,
                     't0': time.monotonic(), 'id': None, 'status': None, 'replaced': False,
                     'progress': Progress(time.monotonic())}
        self.trip_subs = [
            self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                     self._on_trip_status, self.latched),
            self.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                     'navigate_to_pose/_action/feedback',
                                     self._on_trip_feedback, 1)]

    def _end_trip(self, warning=None):
        self.trip = None
        for sub in self.trip_subs:
            self.destroy_subscription(sub)
        self.trip_subs = []
        if warning != self.trip_warning:
            self.trip_warning = warning
            self._publish_state()

    def _on_trip_status(self, msg):
        trip = self.trip
        if trip is None:
            return
        for s in msg.status_list:
            stamp, uuid = s.goal_info.stamp, bytes(s.goal_info.goal_id.uuid)
            newer = stamp.sec * 1_000_000_000 + stamp.nanosec >= trip['sent']
            if trip['id'] is None and newer:
                trip['id'] = uuid
            if uuid == trip['id']:
                trip['status'] = s.status
            elif trip['id'] is not None and newer and s.status in ACTIVE:
                trip['replaced'] = True          # sent somewhere else meanwhile

    def _on_trip_feedback(self, msg):
        if self.trip is not None and bytes(msg.goal_id.uuid) == self.trip['id']:
            self.trip['progress'].update(msg.feedback.distance_remaining, time.monotonic())

    def _check_trip(self):
        """Once a second: is he there, has he given up, or is he stuck?"""
        trip, now = self.trip, time.monotonic()
        if trip is None:
            return
        room, why = trip['room'], None
        if trip['id'] is None:
            if now - trip['t0'] > TAKEN_S:
                self._end_trip(f"he didn't set off for the {room}: navigation did not take the goal")
            return
        if trip['replaced'] or trip['status'] in (GoalStatus.STATUS_SUCCEEDED,
                                                  GoalStatus.STATUS_CANCELED):
            self._end_trip()
            return
        if trip['status'] == GoalStatus.STATUS_ABORTED:
            why = 'the way was blocked, or he got stuck'
        elif trip['progress'].stuck(now):
            why = "he got stuck and wasn't getting any closer"
            req = CancelGoal.Request()
            req.goal_info.goal_id.uuid = list(trip['id'])      # this one, nobody else's
            if self.cancel_clis[0].service_is_ready():
                self.cancel_clis[0].call_async(req)
        if why is None:
            return
        pose, rooms = self._pose(), self.rooms.rooms()
        if pose is not None and room in rooms and \
                rm.room_at(rooms, pose[0], pose[1], edge_m=0.0) == room:
            self.get_logger().info(f'map_filter: {why}, but he is in the {room}: that will do')
            self._end_trip()
        else:
            self.get_logger().warn(f'map_filter: no way to the {room}: {why}')
            self._end_trip(f"he couldn't get to the {room}: {why}")

    def _ask_localizer(self):
        if self.localize is None:
            raise ValueError('there is no localizer here (it runs in nav_helpers)')
        self.localize()
        return {}

    def _stop(self):
        self._end_trip()
        for cli in self.cancel_clis:
            if cli.service_is_ready():
                cli.call_async(CancelGoal.Request())     # no id, no stamp: all goals
        self.get_logger().info('map_filter: Nav2 goals cancelled from the Map Editor')
        return {}

    # --- the panel ------------------------------------------------------------------

    def _publish_state(self):
        doc = self.store.doc
        self.areas_said = self._areas_rev()
        state = {
            'map': self.map_name, 'file': self.store.path, 'exists': self.store.exists,
            'rev': doc['rev'], 'saved': doc['saved'],
            'speck_max_cells': doc['speck_max_cells'], 'soft_value': self.soft_value,
            'occupied': self.occupied, 'edits': doc['edits'],
            'applied': self.applied, 'warnings': list(self.warnings),
            'error': self.store.error, 'stats': self.stats, 'stamp': time.time(),
            'grid': None, 'areas': self._areas_state(),
        }
        if self.raw is not None:
            raw, origin, res, _ = self.raw
            state['grid'] = {'resolution': res, 'origin': list(origin),
                             'width': raw.shape[1], 'height': raw.shape[0]}
        self.state_pub.publish(String(data=json.dumps(state, separators=(',', ':'))))

    def _reply(self, rid, ok, **extra):
        self.reply_pub.publish(String(data=json.dumps({'id': rid, 'ok': ok, **extra})))

    def _on_request(self, msg):
        try:
            self._handle_request(msg)
        except Exception as e:   # noqa: BLE001 - see _update
            self.get_logger().error(f'map_filter: request failed ({type(e).__name__}: {e})')

    def _handle_request(self, msg):
        try:
            req = json.loads(msg.data)
            if not isinstance(req, dict):
                raise ValueError('a request is a JSON object')
        except ValueError as e:
            self._reply(None, False, error=f'bad request: {e}')
            return
        rid = req.get('id')
        action = req.get('action')
        others = {'save_areas': lambda: self._save_areas(req),
                  'go': lambda: self._go(req.get('room')), 'stop': self._stop,
                  'localize': self._ask_localizer}
        if action in others:
            try:
                self._reply(rid, True, **others[action]())
            except (ValueError, TypeError, OSError) as e:
                self._reply(rid, False, error=str(e))
            return
        if action != 'save':
            self._reply(rid, False, error=f'unknown action {action!r}')
            return
        try:
            grid_basis = None
            if self.raw is not None:
                raw, origin, res, _ = self.raw
                grid_basis = me.basis(raw, origin, res, self.occupied)
            rev = self.store.save(req.get('edits') or [],
                                  req.get('speck_max_cells', self.store.doc['speck_max_cells']),
                                  grid_basis, req.get('base_rev'))
        except (ValueError, TypeError, OSError) as e:
            self._reply(rid, False, error=str(e))
            return
        self.get_logger().info(f'map_filter: saved {len(self.store.doc["edits"])} edit(s), '
                               f'speck filter {self.store.doc["speck_max_cells"]} (rev {rev})')
        self._update()
        self._reply(rid, True, rev=rev)

    def _publish_pose(self):
        wanted = self.pose_pub.get_subscription_count() > 0
        if self._own_buffer:
            if wanted and self.listener is None:
                self.buffer = Buffer(cache_time=Duration(seconds=2.0))
                self.listener = TransformListener(self.buffer, self)
            elif not wanted and self.listener is not None:
                self.listener.unregister()
                self.listener = self.buffer = None
        if not wanted or self.buffer is None:
            return
        try:
            tf = self.buffer.lookup_transform('map', self.base, Time())
        except Exception:   # noqa: BLE001 - not localized yet, or no TF: just no marker
            return
        msg = PoseStamped()
        msg.header = tf.header
        t = tf.transform.translation
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = t.x, t.y, t.z
        msg.pose.orientation = tf.transform.rotation
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
