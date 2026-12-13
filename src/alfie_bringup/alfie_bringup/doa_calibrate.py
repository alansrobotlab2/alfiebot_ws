"""
doa_calibrate — measure how the reSpeaker's DOA angle maps to head directions.

    ros2 run alfie_bringup doa_calibrate            # measure, then apply live
    ros2 run alfie_bringup doa_calibrate --dry-run  # measure and print only

The head is held straight (yaw 0, through the mux's `agent` source, which
outranks idle_behavior) and Alfie asks, out loud, for someone to talk from in
front, on its left, on its right and behind it. DOA readings are taken only
while the ASR hears speech (`vad/speech`), not in the first `--onset` s of it
(the array lags a new speaker), not while the reading is still the one held
from before the speech began, and never while Alfie talks. The fit chooses the
sign (does the angle grow counter-clockwise?) and the offset (reading when the
speaker is dead ahead) that best explain all readings; idle_behavior reads
`rel = sign * (raw - offset)`.

The result is set on idle_behavior_node at once (doa_sign, doa_offset_deg are
runtime parameters); copy the printed values into launch/bringup_hw.launch.py's
idle_behavior parameters to keep them across restarts.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Bool, Float32MultiArray

from alfie_msgs.msg import Doa, HeadCmd, ServoCmd, Speaking, SpeechRequest

# (name, prompt, true direction in degrees, counter-clockwise from straight ahead)
POSITIONS = [
    ('front', 'in front of me', 0.0),
    ('left', 'on my left', 90.0),
    ('right', 'on my right', -90.0),
    ('behind', 'behind me', 180.0),
]


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def circ_mean_deg(angles):
    s = sum(math.sin(math.radians(a)) for a in angles)
    c = sum(math.cos(math.radians(a)) for a in angles)
    return math.degrees(math.atan2(s, c)) % 360.0


def fit(samples):
    """``samples`` = [(raw_deg, true_deg)] -> (sign, offset_deg, mean_abs_err_deg)."""
    best = None
    for sign in (1.0, -1.0):
        offset = circ_mean_deg([raw - sign * true for raw, true in samples])
        err = sum(abs(wrap_deg(sign * (raw - offset) - true)) for raw, true in samples)
        err /= len(samples)
        if best is None or err < best[2]:
            best = (sign, offset, err)
    return best


class DoaCalibrate(Node):

    def __init__(self, args):
        super().__init__('doa_calibrate', namespace='alfie')
        self.args = args
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.head_pub = self.create_publisher(HeadCmd, 'cmd/head/agent', qos)
        self.speech_pub = self.create_publisher(
            SpeechRequest, 'speechrequest', QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.vad = False
        self.vad_since = None
        self.speaking = False
        self.speak_end = 0.0
        self.collect = None      # list to append raw angles to, while collecting
        self.last_angle = None   # latest raw reading
        self.onset_angle = None  # reading held when speech began (not evidence)
        self.create_subscription(Bool, 'vad/speech', self._on_vad, qos)
        self.create_subscription(Speaking, 'speaking', self._on_speaking, qos)
        if args.source == 'beams':   # selected beam azimuth (see idle_behavior doa_source)
            self.create_subscription(Float32MultiArray, 'respeaker/beams', self._on_beams, qos)
        else:
            self.create_subscription(Doa, 'respeaker/doa', self._on_doa, qos)
        self.create_timer(0.1, self._hold_head)
        self.turn = int(time.time())
        self.param_cli = self.create_client(SetParameters, args.target + '/set_parameters')

    # --- I/O -------------------------------------------------------------------

    def _hold_head(self):
        cmd = HeadCmd()
        cmd.servos = []
        for target in (0.0, 0.0, 0.0):     # yaw, pitch, roll: straight ahead
            s = ServoCmd()
            s.enabled = True
            s.target_location = target
            s.target_speed = 1.0
            s.target_acceleration = 2.0
            cmd.servos.append(s)
        cmd.eye_pwm = [0, 0]
        self.head_pub.publish(cmd)

    def _on_vad(self, msg):
        if msg.data and not self.vad:
            self.vad_since = time.monotonic()
            # The chip holds its last estimate until speech moves it: until the
            # reading changes, it may be left over from someone else / earlier.
            self.onset_angle = self.last_angle
        self.vad = bool(msg.data)

    def _on_speaking(self, msg):
        if self.speaking and not msg.is_speaking:
            self.speak_end = time.monotonic()
        self.speaking = bool(msg.is_speaking)

    def _on_beams(self, msg):
        d = msg.data
        if len(d) >= 10:
            az = d[8] if not math.isnan(d[8]) else d[3]
            if not math.isnan(az):
                self._on_doa(Doa(angle=int(round(az)) % 360))

    def _on_doa(self, msg):
        now = time.monotonic()
        self.last_angle = msg.angle
        if self.onset_angle is not None:
            if msg.angle == self.onset_angle:
                return
            self.onset_angle = None
        if (self.collect is None or not self.vad or self.speaking
                or now - self.speak_end < 1.0 or self.vad_since is None
                or now - self.vad_since < self.args.onset):
            return
        self.collect.append(float(msg.angle))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def say(self, text):
        print(f'  alfie: {text}')
        self.turn += 1
        for t, more in ((text, True), ('', False)):
            req = SpeechRequest()
            req.text, req.volume, req.turn_id, req.more_follows = t, 100, self.turn, more
            self.speech_pub.publish(req)
        # Wait for it to start, then to finish (bounded either way).
        end = time.monotonic() + 5.0
        while not self.speaking and time.monotonic() < end:
            self.spin_for(0.05)
        end = time.monotonic() + 30.0
        while self.speaking and time.monotonic() < end:
            self.spin_for(0.05)
        self.spin_for(1.0)

    # --- the run ----------------------------------------------------------------

    def measure(self, prompt):
        self.say(f'Please stand {prompt}, about a metre away, and talk to me '
                 'until I say thanks.')
        self.collect = []
        end = time.monotonic() + self.args.timeout
        while len(self.collect) < self.args.samples and time.monotonic() < end:
            self.spin_for(0.1)
        got, self.collect = self.collect, None
        self.say('Thanks.')
        return got

    def run(self):
        print('Holding the head straight (cmd/head/agent).')
        self.spin_for(2.0)
        samples, per_pos = [], []
        for name, prompt, true in POSITIONS:
            got = self.measure(prompt)
            print(f'  {name:6s}: {len(got)} readings'
                  + (f', mean {circ_mean_deg(got):.0f} deg, values {sorted(set(int(a) for a in got))[:12]}'
                     if got else ''))
            per_pos.append((name, true, got))
            samples += [(a, true) for a in got]
        if len({name for name, _, got in per_pos if got}) < 2:
            self.say("I didn't hear enough to calibrate. Let's try again later.")
            print('Not enough positions with readings; nothing changed.')
            return 1
        sign, offset, err = fit(samples)
        print(f'\nFit: doa_sign {sign:+.0f}, doa_offset_deg {offset:.0f}, '
              f'mean error {err:.0f} deg')
        for name, true, got in per_pos:
            if got:
                errs = [wrap_deg(sign * (a - offset) - true) for a in got]
                print(f'  {name:6s}: mean error {sum(errs) / len(errs):+.0f} deg, '
                      f'worst {max(errs, key=abs):+.0f} deg')
        if err > 45.0:
            print('Error is too large to trust (reflections or noise); not applied.')
            self.say("Those readings were too scattered to trust, so I didn't change anything.")
            return 1
        if self.args.dry_run:
            print('--dry-run: not applied.')
        else:
            self.apply(sign, offset)
        print(f"\nTo keep it, set in bringup_hw.launch.py idle_behavior parameters:\n"
              f"    'doa_sign': {sign:.1f}, 'doa_offset_deg': {offset:.1f},")
        self.say(f'Done. My hearing is calibrated, to within about {err:.0f} degrees.')
        return 0

    def apply(self, sign, offset):
        if not self.param_cli.wait_for_service(timeout_sec=3.0):
            print(f'{self.args.target} is not running; not applied.')
            return
        req = SetParameters.Request()
        req.parameters = [Parameter('doa_sign', value=float(sign)).to_parameter_msg(),
                          Parameter('doa_offset_deg', value=float(offset)).to_parameter_msg()]
        fut = self.param_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        ok = fut.result() is not None and all(r.successful for r in fut.result().results)
        print(f'Applied to {self.args.target}: {"ok" if ok else "FAILED"}')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Calibrate the reSpeaker DOA against the head.')
    ap.add_argument('--samples', type=int, default=25, help='readings per position (10 Hz)')
    ap.add_argument('--timeout', type=float, default=30.0, help='seconds to wait per position')
    ap.add_argument('--onset', type=float, default=0.5, help='skip this much of each utterance')
    ap.add_argument('--target', default='/alfie/idle_behavior_node')
    ap.add_argument('--source', choices=['beams', 'doa'], default='beams',
                    help='beams: selected beam azimuth (default); doa: DOA_VALUE')
    ap.add_argument('--dry-run', action='store_true')
    args, ros_args = ap.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = DoaCalibrate(args)
    try:
        return node.run()
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
