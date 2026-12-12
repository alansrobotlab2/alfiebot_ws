#!/usr/bin/env python3
"""
Headless stereo calibration of the head cameras (bringup must be running).

Hold the printed chessboard (config/stereo_calibration/chessboard_letter.pdf in
alfie_bringup) in front of Alfie. He says where to move it from where it is now
("about 2 board widths up and to my left"; directions are his); hold still and
each accepted view is counted aloud, with what it lacked if it did not count
towards the request. When nothing is being accepted he says why (board leaving
his view, tilted too far, moving, a view he already has) and what to change
(calib_guide.py). He asks for the board about 40 cm from his eyes (25 cm for the
close-ups, 75 cm for the far views) and does not take one beyond 60 cm (90 cm once
far views are asked for): he says how much closer to come. Nothing is taken before
he has said how to hold the board. When the view is covered it solves, prints the checks
and, if they all pass, writes left_full.yaml / right_full.yaml (stream:=full, the
800x582 eyes alfie_depth uses) or left.yaml / right.yaml (stream:=wide, 352x256).

    ros2 run alfie_depth stereo_calibrate --ros-args \\
        -p board_width_mm:=243.0 -p board_height_mm:=162.0                 # full eyes
    ros2 run alfie_depth stereo_calibrate --ros-args -p stream:=wide ...  # GR00T stream
    ros2 service call /alfie/depth/stereo_calibrate/solve std_srvs/srv/Trigger   # solve now
    ros2 service call /alfie/depth/stereo_calibrate/undo  std_srvs/srv/Trigger   # drop last
    ros2 run alfie_depth stereo_calibrate --solve ~/alfiebot_ws/data/stereo_calibration/<session>

hold_head:=true centres the head and keeps it still (idle face tracking would move it).
Every frame that is not accepted is counted with its reason (eyes out of sync, board
not found in an eye, board moving, too close to an accepted view); the reason is
logged when it changes and the counts every 3 s. still_px (0.5) is how far a corner
may move between frames for the board to count as still, in 352-wide pixels like
every pixel limit here (scaled up for the full eyes).
Capture ends when the view is covered, or at max_views (60).

board_width_mm / board_height_mm are MEASURED on the print: outer edge to outer edge
of the whole black/white pattern. The solved baseline must agree with the URDF's
(CAD) baseline within calib_core.LIMITS['cad_baseline_pct'], which catches a wrong
measurement; cad_baseline_check:=false (or --no-cad-check with --solve) skips that
check if the CAD itself is in doubt. Every accepted pair is saved, so a session can be
re-solved. Live view with coverage (Foxglove Image panel):
/alfie/depth/stereo_calibrate/preview/compressed
"""
import glob
import json
import os
import shutil
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from alfie_depth import calib_core as cc
from alfie_depth.calib_guide import Guide, greeting
from alfie_depth.urdf_geometry import stereo_baseline_m
from alfie_msgs.msg import HeadCmd, ServoCmd, Speaking, SpeechRequest

PAIR_TOLERANCE_S = 0.010
STILL_PX = 0.5              # default still_px: max corner motion between frames
QUIET_S = 3.5               # silence after he stops talking before the next prompt
SAY_S_PER_CHAR = 0.07       # how long a sentence takes to say, when TTS does not report
TALLY_EVERY_S = 3.0         # how often the rejection counts are logged
CALIB_DIR = '~/alfiebot_ws/src/alfie_bringup/config/stereo_calibration'
DATA_DIR = '~/alfiebot_ws/data/stereo_calibration'


def install(cal, out_dir, session):
    """Write both YAMLs to the session, and to ``out_dir`` if every check passed.
    Existing files there are kept with a timestamp suffix."""
    dirs = [session] + ([] if cal['problems'] else [out_dir])
    for d in dirs:
        os.makedirs(d, exist_ok=True)
        for side in ('left', 'right'):
            path = os.path.join(d, cc.yaml_name(side, cal['size']))
            if os.path.exists(path) and d == out_dir:
                shutil.copy2(path, path + time.strftime('.%Y%m%d-%H%M%S.bak'))
            with open(path, 'w') as f:
                yaml.safe_dump(cc.to_yaml(cal, side), f, sort_keys=False)
    return dirs[-1]


def cad_baseline(enabled, log):
    """The URDF's stereo baseline (m) for the calibration check, or None."""
    if not enabled:
        log('URDF baseline check disabled')
        return None
    b = stereo_baseline_m()
    if b is None:
        log('URDF baseline not found (alfie_urdf installed?); check skipped')
    else:
        log(f'URDF baseline {b * 1000:.1f} mm')
    return b


def solve_session(session, out_dir, cad=None):
    """Re-detect and solve the saved pairs of a session."""
    with open(os.path.join(session, 'board.json')) as f:
        board = json.load(f)
    lefts, rights, size = [], [], None
    for lp in sorted(glob.glob(os.path.join(session, 'left_*.png'))):
        a = cv2.imread(lp, cv2.IMREAD_GRAYSCALE)
        b = cv2.imread(lp.replace('left_', 'right_'), cv2.IMREAD_GRAYSCALE)
        if a is None or b is None:
            continue
        pa, pb = cc.detect(a), cc.detect(b)
        if pa is None or pb is None:
            continue
        size = a.shape[::-1]
        lefts.append(pa)
        rights.append(cc.match_order(pa, pb))
    if len(lefts) < 12:
        raise RuntimeError(f'only {len(lefts)} usable pairs in {session}')
    cal = cc.solve(lefts, rights, size, board['pitch_x'], board['pitch_y'], cad)
    where = install(cal, out_dir, session)
    return cal, where


class StereoCalibrateNode(Node):
    def __init__(self):
        super().__init__('stereo_calibrate', namespace='/alfie/depth')
        p = self.declare_parameter
        stream = p('stream', 'full').value
        left = p('left_topic', f'/alfie/stereo_camera/left_{stream}/image_raw/compressed').value
        right = p('right_topic', f'/alfie/stereo_camera/right_{stream}/image_raw/compressed').value
        nominal = (cc.SQUARES_X * cc.NOMINAL_MM, cc.SQUARES_Y * cc.NOMINAL_MM)
        width = float(p('board_width_mm', 0.0).value)
        height = float(p('board_height_mm', 0.0).value)
        self.speak = bool(p('speak', True).value)
        self.min_views = int(p('min_views', 35).value)
        self.max_views = int(p('max_views', 60).value)
        hold_head = bool(p('hold_head', False).value)
        # A hand-held board jitters; raise this if the log keeps saying "board
        # moving" by a little while it is held still (blur costs corner accuracy).
        self.still_px = float(p('still_px', STILL_PX).value)
        self.cad = cad_baseline(bool(p('cad_baseline_check', True).value),
                                self.get_logger().info)
        self.out_dir = os.path.expanduser(p('output_dir', CALIB_DIR).value)
        data_dir = os.path.expanduser(p('data_dir', DATA_DIR).value)
        if width <= 0 or height <= 0:
            raise SystemExit(
                'measure the printed pattern, outer edge to outer edge, and pass '
                f'board_width_mm / board_height_mm (nominal {nominal[0]:.0f} x {nominal[1]:.0f})')
        for got, want in zip((width, height), nominal):
            if abs(got / want - 1) > 0.06:
                raise SystemExit(f'measured {got} mm is far from the nominal {want:.0f} mm: '
                                 'print at 100% ("actual size") or check the measurement')
        self.pitch = (width / cc.SQUARES_X / 1000.0, height / cc.SQUARES_Y / 1000.0)
        self.session = os.path.join(data_dir, time.strftime('%Y%m%d-%H%M%S'))
        os.makedirs(self.session)
        with open(os.path.join(self.session, 'board.json'), 'w') as f:
            json.dump({'pitch_x': self.pitch[0], 'pitch_y': self.pitch[1]}, f)

        self.cov = self.guide = None
        self.pairs = []             # (left pts, right pts)
        self.prev = None
        self.latest = {}
        self.busy = self.done = False
        self.talking = False        # TTS reports it is speaking
        self.quiet_from = 0.0       # when the last thing said should be over
        self.last_pair = time.monotonic()
        self.greeted = False
        # Why frames are not accepted: the reason is logged when it changes,
        # and the counts every TALLY_EVERY_S (frames arrive too fast to log each).
        self.last_reason = None
        self.tally = {}
        self.create_timer(TALLY_EVERY_S, self._log_tally)
        self.lock = threading.Lock()
        self.speech = self.create_publisher(SpeechRequest, '/alfie/speechrequest', 10)
        self.create_subscription(
            Speaking, '/alfie/speaking', self._on_speaking,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.preview = self.create_publisher(CompressedImage, '~/preview/compressed',
                                             qos_profile_sensor_data)
        for side, topic in (('left', left), ('right', right)):
            self.create_subscription(CompressedImage, topic,
                                     lambda m, s=side: self._on_image(s, m),
                                     qos_profile_sensor_data)
        self.create_service(Trigger, '~/solve', self._on_solve)
        self.create_service(Trigger, '~/undo', self._on_undo)
        self.create_timer(1.0, self._prompt)
        if hold_head:
            # The agent's mux input: above idle's face tracking, below GR00T/VR/tools
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.head = self.create_publisher(HeadCmd, '/alfie/cmd/head/agent', qos)
            self.create_timer(0.05, self._hold_head)
        self.get_logger().info(f'session {self.session}; pitch {self.pitch[0] * 1000:.3f} x '
                               f'{self.pitch[1] * 1000:.3f} mm; waiting for the board')

    def say(self, text):
        self.get_logger().info(f'SAY: {text}')
        self.quiet_from = (max(self.quiet_from, time.monotonic())
                           + SAY_S_PER_CHAR * len(text) + QUIET_S)
        if self.speak:
            self.speech.publish(SpeechRequest(text=text, volume=100))

    def _on_speaking(self, msg):
        if self.talking and not msg.is_speaking:
            # TTS knows better than the estimate when he finished
            self.quiet_from = time.monotonic() + QUIET_S
        self.talking = bool(msg.is_speaking)

    def _still_talking(self):
        return self.talking or time.monotonic() < self.quiet_from - QUIET_S

    def _hold_head(self):
        if self.done:
            return
        servo = ServoCmd(enabled=True, target_location=0.0, target_speed=0.5,
                         target_acceleration=4.0, target_torque=0.0)
        cmd = HeadCmd(servos=[servo] * 3)
        cmd.eye_pwm = [0, 0]
        self.head.publish(cmd)

    def _on_image(self, side, msg):
        self.latest[side] = msg
        if len(self.latest) < 2 or self.busy or self.done:
            return
        a, b = self.latest['left'], self.latest['right']
        dt = Time.from_msg(a.header.stamp).nanoseconds - Time.from_msg(b.header.stamp).nanoseconds
        if abs(dt) > PAIR_TOLERANCE_S * 1e9:
            self._reject('eyes out of sync', f'{dt / 1e6:+.1f} ms apart '
                         f'(limit {PAIR_TOLERANCE_S * 1e3:.0f} ms)')
            return
        self.latest = {}
        self.last_pair = time.monotonic()
        # Detect off the executor thread; frames arriving meanwhile are dropped.
        self.busy = True
        threading.Thread(target=self._process, args=(a, b), daemon=True).start()

    def _process(self, a, b):
        try:
            imgs = [cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
                    for m in (a, b)]
            if any(i is None for i in imgs):
                self._reject('JPEG decode failed')
                return
            grays = [cv2.cvtColor(i, cv2.COLOR_BGR2GRAY) for i in imgs]
            pts = [cc.detect(g) for g in grays]
            found = pts[0] is not None and pts[1] is not None
            if found:
                pts[1] = cc.match_order(pts[0], pts[1])
            with self.lock:
                if self.done:
                    return
                if self.cov is None:
                    self.cov = cc.Coverage(grays[0].shape[::-1], *self.pitch, self.min_views)
                    self.guide = Guide(self.cov)
                if found:
                    self.guide.seen(pts[0], pts[1], time.monotonic())
                    # Nothing is taken before he has said how to hold the board
                    if self.greeted:
                        self._consider(grays, pts)
                else:
                    self.prev = None
                    missing = [s for s, p in zip(('left', 'right'), pts) if p is None]
                    self.guide.note('lost', missing=missing)
                    self._reject(f"board not found in {' and '.join(missing)} eye"
                                 f"{'s' if len(missing) == 2 else ''}",
                                 'the whole pattern and its white border must be visible, '
                                 'without glare')
                self._publish_preview(imgs, pts)
        except Exception as e:  # noqa: BLE001 - one bad frame must not stop the session
            self.get_logger().error(f'frame failed: {e!r}', throttle_duration_sec=5.0)
        finally:
            self.busy = False

    def _consider(self, grays, pts):
        prev, self.prev = self.prev, pts
        # Before the stillness check: someone walking closer is moving, and
        # "hold still" would be the wrong thing to say.
        far = self.cov.too_far(pts[0])
        if far is not None:
            ask, farthest = self.cov.band()
            self.guide.note('far', by=far)
            self._reject('board too far away',
                         f'{far + ask:.2f} m, at most {farthest:.2f} m is taken now '
                         f'(asked for: {ask:.2f} m); {self.cov.describe(pts[0])}')
            return
        if prev is None:
            self._reject('board found, waiting for a second frame to check it is still')
            return
        # An order flip between frames is not motion
        moved = max(min(np.abs(n - o).max(), np.abs(n - o[::-1]).max())
                    for n, o in zip(pts, prev))
        limit = self.still_px * cc.px_scale(self.cov.size)
        if moved > limit:
            self.guide.note('moving', ratio=moved / limit)
            self._reject('board moving', f'a corner moved {moved:.2f} px since the last '
                         f'frame (limit {limit:.2f} px); {self.cov.describe(pts[0])}')
            return
        same = self.cov.similar(pts[0])
        if same is not None:
            i, shift, change, angle = same
            self.guide.note('similar')
            self._reject('too close to an accepted view',
                         f'view {i + 1}: centre {shift:.0f} px away '
                         f'(need {25 * cc.px_scale(self.cov.size):.0f}), distance '
                         f'{change * 100:+.0f}% (need 15%), angle {angle:.0f} deg (need 10); '
                         f'{self.cov.describe(pts[0])}')
            return
        n = len(self.pairs)
        for side, g in zip(('left', 'right'), grays):
            cv2.imwrite(os.path.join(self.session, f'{side}_{n:03d}.png'), g)
        self.pairs.append((pts[0], pts[1]))
        self.cov.add(*pts)
        self.last_reason = None
        self.get_logger().info(f'ACCEPTED view {n + 1}: {self.cov.describe(pts[0])}')
        self.get_logger().info(self.cov.summary())
        # While he is still talking only the count is said, so prompts do not
        # queue up behind each other; the request follows with the next prompt.
        text = self.guide.accepted(pts[0], pts[1], brief=self._still_talking())
        if text is None or len(self.pairs) >= self.max_views:
            self.done = True
            threading.Thread(target=self._solve_and_exit, daemon=True).start()
        else:
            self.say(text)

    def _reject(self, reason, detail=''):
        """Count a frame that was not accepted; log the reason when it changes."""
        count, _ = self.tally.get(reason, (0, ''))
        self.tally[reason] = (count + 1, detail)
        if reason != self.last_reason:
            self.last_reason = reason
            self.get_logger().info(f'not accepted: {reason}' + (f' ({detail})' if detail else ''))

    def _log_tally(self):
        tally, self.tally = self.tally, {}
        if tally and not self.done:
            lines = [f'  {count:3d} x {reason}' + (f' (latest: {detail})' if detail else '')
                     for reason, (count, detail) in
                     sorted(tally.items(), key=lambda kv: -kv[1][0])]
            self.get_logger().info(f'frames not accepted in the last {TALLY_EVERY_S:.0f} s '
                                   f'({len(self.pairs)} views so far):\n' + '\n'.join(lines))

    def _prompt(self):
        """After a silence: why nothing is being accepted, or the request again."""
        now = time.monotonic()
        if self.done or self.talking or now < self.quiet_from:
            return
        if self.cov is None:
            if not self.latest:
                self.get_logger().warn('no camera pairs yet; is bringup running?',
                                       throttle_duration_sec=5.0)
            return
        if not self.greeted:
            self.greeted = True
            self.say(greeting(self.cov))
            return
        if now - self.last_pair > 5.0:
            self.say('I am not getting pictures from both eyes together. One moment.')
            return
        with self.lock:
            text = self.guide.prompt(now)
        if text:
            self.say(text)

    def _solve(self):
        self.say(f'I have {len(self.pairs)} views. You can put the board down. '
                 'Solving takes about a minute.')
        try:
            cal = cc.solve([p[0] for p in self.pairs], [p[1] for p in self.pairs],
                           self.cov.size, *self.pitch, self.cad)
            where = install(cal, self.out_dir, self.session)
        except Exception as e:  # noqa: BLE001 - keep the session; it can be re-solved
            self.get_logger().error(f'solve failed: {e!r}')
            self.say('Solving failed. The pictures are saved.')
            return f'solve failed: {e}'
        text = cc.report(cal)
        self.get_logger().info(f'\n{text}\nwritten to {where}')
        if cal['problems']:
            self.say('Calibration did not pass, and the old one is kept: '
                     + '; '.join(cal['problems']))
        else:
            self.get_logger().info('to use it: colcon build --packages-select alfie_bringup, '
                                   'then restart the depth pipeline')
            self.say('Calibration passed. The new files are saved.')
        return text

    def _solve_and_exit(self):
        self._solve()
        self.get_logger().info('finished; exiting')
        time.sleep(3.0)             # let the last speech request go out
        rclpy.try_shutdown()

    def _on_solve(self, req, res):
        if len(self.pairs) < 12:
            res.success, res.message = False, f'only {len(self.pairs)} views, need 12'
            return res
        self.done = True
        with self.lock:
            res.message = self._solve()
        res.success = 'PROBLEM' not in res.message and 'failed' not in res.message
        return res

    def _on_undo(self, req, res):
        with self.lock:
            if not self.pairs or self.done:
                res.success, res.message = False, 'nothing to undo'
                return res
            self.pairs.pop()
            n = len(self.pairs)
            for side in ('left', 'right'):
                os.remove(os.path.join(self.session, f'{side}_{n:03d}.png'))
            cov = cc.Coverage(self.cov.size, *self.pitch, self.min_views)
            for p in self.pairs:
                cov.add(*p)
            self.cov = cov
            self.guide.reset(cov)
        res.success, res.message = True, f'{n} views left'
        return res

    def _publish_preview(self, imgs, pts):
        if not self.preview.get_subscription_count():
            return
        out = []
        for e, (img, p) in enumerate(zip(imgs, pts)):
            img = img.copy()
            h, w = img.shape[:2]
            for y in range(cc.Coverage.GY):
                for x in range(cc.Coverage.GX):
                    if self.cov.cells[e, y, x] >= cc.Coverage.CELL_MIN:
                        cv2.rectangle(img, (x * w // cc.Coverage.GX, y * h // cc.Coverage.GY),
                                      ((x + 1) * w // cc.Coverage.GX - 2,
                                       (y + 1) * h // cc.Coverage.GY - 2), (0, 200, 0), 1)
            if p is not None:
                cv2.drawChessboardCorners(img, (cc.COLS, cc.ROWS), p.reshape(-1, 1, 2), True)
            out.append(img)
        img = cv2.resize(np.hstack(out), None, fx=2, fy=2)
        cv2.putText(img, f'{len(self.pairs)} {self.guide.request()}', (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        msg = CompressedImage(format='jpeg')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.data = cv2.imencode('.jpg', img)[1].tobytes()
        self.preview.publish(msg)


def main(args=None):
    if '--solve' in sys.argv:
        session = os.path.expanduser(sys.argv[sys.argv.index('--solve') + 1])
        cad = cad_baseline('--no-cad-check' not in sys.argv, print)
        cal, where = solve_session(session, os.path.expanduser(CALIB_DIR), cad)
        print(cc.report(cal))
        print(f'written to {where}')
        return
    rclpy.init(args=args)
    node = StereoCalibrateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
