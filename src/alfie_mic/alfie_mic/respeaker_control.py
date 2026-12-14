"""
respeaker_control node — owns the reSpeaker XVF3800 USB control interface.

Responsibilities:
  * Apply DSP tuning (AGC / echo suppression) once at startup.
  * Poll direction-of-arrival and publish it on /respeaker/doa.
  * Drive the 12-LED ring from /respeaker/led_command.
  * With `stop_button` (default on) the mute button is Alfie's stop button
    (stop_button.py). The red mute LED means "stopped":
      - pressed while running: engages the command_mux e-stop, cuts speech,
        and holds respeaker/stop_button (latched Bool) true, which keeps TTS
        quiet until it is pressed again;
      - an e-stop from anywhere else (tilt, servo fault, joystick) lights the
        LED too, by setting the board's mute line from here;
      - pressed while the LED is lit: clears the e-stop, whoever engaged it.
    The mute line cuts the mic in hardware, so Alfie is deaf while stopped.
    A press is read from the mute line and from the button itself; why both
    is in stop_button.py.

This is the *single* owner of the pyusb control handle. Audio capture
(audio_publisher) goes through ALSA and does not touch USB control, so the two
nodes can run side by side without fighting over the device.
"""
import errno
import math
import re
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult

from std_msgs.msg import Bool, Empty, Float32MultiArray, Header, UInt32MultiArray
from std_srvs.srv import Trigger
from alfie_msgs.msg import Doa, LedCommand

from alfie_mic import stop_button
from alfie_mic.xvf3800 import respeaker as xvf3800

# Fixed DSP tuning applied once at startup. See xvf3800/respeaker.py.
XVF3800_TUNING = [
    ("PP_AGCMAXGAIN", [1000.0]),
    ("PP_AGCDESIREDLEVEL", [0.03]),
    ("LED_GAMMIFY", [1]),   # gamma-correct the ring so breath/crossfade fade smoothly
]

# Live-tunable AEC / post-processing params: ROS param -> (XVF3800 param, is_float).
# Tune at runtime to explore double-talk / barge-in behaviour, e.g.
#   ros2 param set /alfie/respeaker_control pp_nlatten 0
# A float param left at its sentinel default (-1) is not written (firmware default
# kept); the on/off ints are always written at startup.
AEC_TUNABLES = {
    'pp_agc_onoff': ('PP_AGCONOFF', False, 1),
    'pp_echo':      ('PP_ECHOONOFF', False, 1),
    'pp_nlatten':   ('PP_NLATTENONOFF', False, 1),
    'ref_gain':     ('AUDIO_MGR_REF_GAIN', True, -1.0),
    'mic_gain':     ('AUDIO_MGR_MIC_GAIN', True, -1.0),
    'pp_min_ns':    ('PP_MIN_NS', True, -1.0),
    'pp_min_nn':    ('PP_MIN_NN', True, -1.0),
}

# ALSA playback mixer on the reSpeaker's USB-audio interface. This is a
# USB-audio-class control, independent of the XVF3800 USB DSP control handle,
# and it resets on replug. The board ships the mono speaker path (PCM,1) at
# -20 dB, which makes the 5W speaker far too quiet, so we drive both playback
# controls to 0 dB (max scale = 60) at startup, the same way we apply DSP tuning.
RESPEAKER_ALSA_NAME_MATCH = ("respeaker", "xvf", "seeed")
XVF3800_PCM_CONTROLS = ("PCM,0", "PCM,1")
XVF3800_PCM_MAX = 60

DOA_POLL_HZ = 10.0

# Stop button (the board's mute button). Its own, fast poll: two transfers,
# under 2 ms. A press the board does not latch on its mute line is only seen
# while the button is down (130-260 ms for a deliberate press, measured).
BUTTON_POLL_HZ = 50.0
MUTE_GPO_INDEX = 1      # GPO_READ_VALUES order: X0D11, X0D30 (mute line), ...
BUTTON_GPI_INDEX = 0    # GPI_READ_VALUES order: X1D09 (the button, low while held), ...
MUTE_PIN = 30           # GPO_WRITE_VALUE [pin, level]
# Say so when two polls are further apart than this: a press that fell wholly
# inside such a gap can go unseen.
POLL_STALL_S = 0.1
# After the button asks for the clear, keep asking command_mux for the reset
# this long (it may be restarting), then give up and say so.
RESET_RETRY_S = 5.0

# The board re-enumerates on a power blip or replug, which invalidates the pyusb
# handle permanently: every transfer then fails with ENODEV and the node would
# sit there warning forever. Drop the handle and re-find() the device instead.
RECONNECT_PERIOD_S = 2.0
# errnos that mean "this handle is dead, stop using it".
USB_DEAD_ERRNOS = (errno.ENODEV, errno.ENXIO, errno.EPIPE)
# ...and a transient error (e.g. EIO) that keeps repeating means the same thing.
USB_FAIL_LIMIT = 5


class ReSpeakerControl(Node):
    def __init__(self):
        super().__init__('respeaker_control')

        self.mic = None
        self._usb_fails = 0
        # Last values written to the ring, so streamed animations (e.g. the
        # THINKING crossfade at 30 Hz) only issue a USB write for the field that
        # actually changed — usually just LED_COLOR — keeping the DOA poll on the
        # same USB handle responsive. Cleared on reconnect: a re-enumerated board
        # is back at its defaults, so every field must be rewritten.
        self._led_last = {}

        # Params are declared once, up front; their values are (re)written to the
        # device on every connect.
        self._setup_aec_params()

        # DOA publisher (best-effort, latest-sample telemetry).
        doa_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.doa_pub = self.create_publisher(Doa, 'respeaker/doa', doa_qos)
        # Diagnostics: the chip's per-beam azimuths and speech energies, which
        # (unlike DOA_VALUE) don't wait for its own speech detector. Published
        # with each DOA poll on respeaker/beams as Float32MultiArray:
        #   [0:4]  AEC_AZIMUTH_VALUES deg (beam 1, beam 2, free-running, auto-select)
        #   [4:8]  AEC_SPENERGY_VALUES (same beams)
        #   [8:10] AUDIO_MGR_SELECTED_AZIMUTHS deg
        self.publish_beams = bool(self.declare_parameter('publish_beams', True).value)
        self.beams_pub = self.create_publisher(Float32MultiArray, 'respeaker/beams', doa_qos)

        # LED command subscriber (reliable — commands should not be dropped).
        self.led_sub = self.create_subscription(
            LedCommand, 'respeaker/led_command', self._on_led_command, 10)
        # The DOA effect's two colours [ring, pointer] (it ignores LED_COLOR).
        self.doa_colors_sub = self.create_subscription(
            UInt32MultiArray, 'respeaker/led_doa_colors', self._on_doa_colors, 10)

        # Stop button (the board's mute button; see the module docstring).
        self._latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._stop = stop_button.StopButton()
        self._pressed_sent = None    # what respeaker/stop_button last said
        self._estop_sent = False     # our latched `estop` sample is out there
        self._reset_deadline = None  # a reset is owed to command_mux until then
        self._last_poll = None
        self.stop_button = bool(self.declare_parameter('stop_button', True).value)
        if self.stop_button:
            self.pressed_pub = self.create_publisher(
                Bool, 'respeaker/stop_button', self._latched)
            self.estop_pub = self.create_publisher(Empty, 'estop', self._latched)
            # The same hard stop as the spoken "stop": TTS cuts off, the agent
            # drops its turn and stops its task.
            self.barge_pub = self.create_publisher(
                Empty, 'barge_in',
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.reset_cli = self.create_client(Trigger, 'estop_reset')
            self.create_subscription(Bool, 'estop_state', self._on_estop_state,
                                     self._latched)

        if not self._connect():
            self.get_logger().error(
                'reSpeaker XVF3800 not found on USB (2886:001a). '
                'DOA/LED control disabled until it appears; '
                'check the udev rule and connection.')
            # Playback gain is an ALSA control, so try it even without the USB
            # DSP handle — the card may still be enumerated.
            self._apply_playback_gain()

        self.create_timer(1.0 / DOA_POLL_HZ, self._poll_doa)
        self.create_timer(1.0 / BUTTON_POLL_HZ, self._poll_button)
        self.create_timer(RECONNECT_PERIOD_S, self._reconnect)

    # ------------------------------------------------------------------
    # connection management
    # ------------------------------------------------------------------
    def _connect(self):
        """Open the USB control handle and push all device state to it.

        Also the post-replug recovery path, so everything the board forgets on
        re-enumeration (DSP tuning, AEC params, LED ring, ALSA playback mixer)
        gets reapplied here. Returns True if the device was found.
        """
        mic = xvf3800.find()
        if mic is None:
            return False

        self.mic = mic
        self._usb_fails = 0
        self._led_last = {}
        self._stop.reset()      # the board forgets the mute on re-enumeration
        try:
            version = '.'.join(str(v) for v in self.mic.read("VERSION"))
            self.get_logger().info(f'reSpeaker XVF3800 found, firmware {version}')
        except Exception as e:
            self.get_logger().info(f'reSpeaker XVF3800 found (version read failed: {e})')
        self._apply_tuning()
        self._write_all_aec()
        self._apply_playback_gain()
        return True

    def _reconnect(self):
        if self.mic is not None:
            return
        if self._connect():
            self.get_logger().info('reSpeaker XVF3800 reconnected.')

    def _drop_device(self, reason):
        """Release a handle that can no longer be used; _reconnect picks it up."""
        if self.mic is None:
            return
        self.get_logger().warn(
            f'reSpeaker USB handle lost ({reason}); will retry every '
            f'{RECONNECT_PERIOD_S:g}s.')
        try:
            self.mic.close()
        except Exception:
            pass
        self.mic = None
        self._usb_fails = 0

    def _note_usb_error(self, what, exc):
        """Log a failed transfer and drop the handle if the device is gone."""
        self.get_logger().warn(f'{what} failed ({type(exc).__name__}: {exc})',
                               throttle_duration_sec=5.0)
        # USBError subclasses OSError, so a dead device shows up as errno.
        code = getattr(exc, 'errno', None)
        if code in USB_DEAD_ERRNOS:
            self._drop_device(f'errno {code}')
            return
        self._usb_fails += 1
        if self._usb_fails >= USB_FAIL_LIMIT:
            self._drop_device(f'{self._usb_fails} consecutive errors')

    def _apply_tuning(self):
        for name, value in XVF3800_TUNING:
            try:
                self.mic.write(name, value)
            except Exception as e:
                self._note_usb_error(f'Mic tuning {name}={value}', e)

    def _setup_aec_params(self):
        """Declare the AEC/post-processing params and register a live-update
        callback so they can be tuned at runtime. Values reach the device in
        _write_all_aec(), which runs on every connect."""
        for pname, (_xvf, _is_float, default) in AEC_TUNABLES.items():
            self.declare_parameter(pname, default)
        self.add_on_set_parameters_callback(self._on_set_params)

    def _write_all_aec(self):
        """Push every declared AEC param to the (re)connected device."""
        for pname in AEC_TUNABLES:
            self._write_aec(pname, self.get_parameter(pname).value)
        applied = {p: self.get_parameter(p).value for p in AEC_TUNABLES}
        self.get_logger().info(f'AEC params: {applied}')

    def _write_aec(self, pname, value):
        """Write one AEC param to the device (skips float sentinels < 0)."""
        if self.mic is None:
            return
        xvf, is_float, _ = AEC_TUNABLES[pname]
        value = float(value) if is_float else int(value)
        if is_float and value < 0:
            return   # sentinel: leave firmware default
        try:
            self.mic.write(xvf, [value])
        except Exception as e:
            self._note_usb_error(f'AEC write {xvf}={value}', e)

    def _on_set_params(self, params):
        for p in params:
            if p.name in AEC_TUNABLES:
                self._write_aec(p.name, p.value)
                self.get_logger().info(f'AEC {p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    def _apply_playback_gain(self):
        card = self._find_alsa_card()
        if card is None:
            self.get_logger().warn(
                'reSpeaker ALSA card not found; leaving playback mixer unchanged.')
            return
        for ctrl in XVF3800_PCM_CONTROLS:
            try:
                subprocess.run(
                    ['amixer', '-c', str(card), 'sset', ctrl, str(XVF3800_PCM_MAX)],
                    check=True, capture_output=True, text=True)
            except Exception as e:
                self.get_logger().warn(
                    f'Playback gain {ctrl}={XVF3800_PCM_MAX} failed '
                    f'({type(e).__name__}: {e})')
        self.get_logger().info(
            f'reSpeaker playback mixer set to max on ALSA card {card}')

    @staticmethod
    def _find_alsa_card():
        """Return the ALSA card index for the reSpeaker, or None."""
        try:
            with open('/proc/asound/cards') as f:
                text = f.read()
        except OSError:
            return None
        for line in text.splitlines():
            m = re.match(r'\s*(\d+)\s', line)
            if m and any(k in line.lower() for k in RESPEAKER_ALSA_NAME_MATCH):
                return int(m.group(1))
        return None

    def _poll_doa(self):
        if self.mic is None:
            return
        try:
            angle, speech = self.mic.read("DOA_VALUE")
        except Exception as e:
            self._note_usb_error('DOA read', e)
            return

        self._usb_fails = 0
        msg = Doa()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'respeaker'
        msg.angle = int(angle)
        msg.speech_detected = bool(speech)
        self.doa_pub.publish(msg)
        if self.publish_beams:
            self._poll_beams()

    def _poll_beams(self):
        try:
            az = self.mic.read("AEC_AZIMUTH_VALUES")
            en = self.mic.read("AEC_SPENERGY_VALUES")
            sel = self.mic.read("AUDIO_MGR_SELECTED_AZIMUTHS")
        except Exception as e:
            self._note_usb_error('beam read', e)
            return
        out = Float32MultiArray()
        out.data = ([float(math.degrees(a)) for a in az] + [float(e) for e in en]
                    + [float(math.degrees(a)) for a in sel])
        self.beams_pub.publish(out)

    # ------------------------------------------------------------------
    # stop button
    # ------------------------------------------------------------------
    def _poll_button(self):
        if not self.stop_button:
            return
        # Before the reading: a reset asked for on one poll goes out on the
        # next, so TTS has unmuted before command_mux's "E-stop cleared".
        self._send_owed_reset()
        if self.mic is None:
            self._last_poll = None
            return
        try:
            line = bool(self.mic.read("GPO_READ_VALUES")[MUTE_GPO_INDEX])
            down = not self.mic.read("GPI_READ_VALUES")[BUTTON_GPI_INDEX]
        except Exception as e:
            self._note_usb_error('stop button read', e)
            self._last_poll = None
            return
        now = time.monotonic()
        if self._last_poll is not None and now - self._last_poll > POLL_STALL_S:
            self.get_logger().warn(
                f'stop button poll stalled {1000 * (now - self._last_poll):.0f} ms',
                throttle_duration_sec=30.0)
        self._last_poll = now
        self._act(self._stop.reading(line, down, now), now)

    def _on_estop_state(self, msg: Bool):
        now = time.monotonic()
        self._act(self._stop.estop_state(msg.data, now), now)

    def _act(self, action, now):
        """Carry out what stop_button.StopButton decided, then set the LED."""
        if action == stop_button.HOLD:
            self._reset_deadline = None
            self._publish_pressed()     # first: TTS mutes, the reason is known
            self._engage('stop button pressed')
            self.barge_pub.publish(Empty())
        elif action == stop_button.CLEAR:
            self.get_logger().warn('stop button pressed: clearing the e-stop')
            self._reset_deadline = now + RESET_RETRY_S
        elif action == stop_button.REENGAGE:
            # A pressed stop button can't be reset from elsewhere (joystick,
            # voice, a restarted command_mux).
            self._engage('e-stop reset while the stop button holds it')
        self._publish_pressed()
        want = self._stop.line_wanted(now, self._reset_deadline is not None)
        if want is not None and want != self._stop.line and self.mic is not None:
            self._write_mute(want)

    def _publish_pressed(self):
        pressed = self._stop.pressed
        if pressed is None or pressed == self._pressed_sent:
            return
        self._pressed_sent = pressed
        self.pressed_pub.publish(Bool(data=pressed))
        if not pressed and self._estop_sent:
            self._forget_estop()

    def _engage(self, why):
        self.get_logger().warn(f'{why}: e-stop engaged')
        self.estop_pub.publish(Empty())
        self._estop_sent = True

    def _forget_estop(self):
        """Drop our latched `estop` sample by starting a new publisher.

        A latched publisher replays its last sample to every late subscriber:
        left alone, a command_mux restarted hours after the button was released
        would come up stopped by that old press.
        """
        self.destroy_publisher(self.estop_pub)
        self.estop_pub = self.create_publisher(Empty, 'estop', self._latched)
        self._estop_sent = False

    def _send_owed_reset(self):
        if self._reset_deadline is None:
            return
        if self.reset_cli.service_is_ready():
            self.reset_cli.call_async(Trigger.Request())
            self._reset_deadline = None
        elif time.monotonic() > self._reset_deadline:
            self.get_logger().error(
                'estop_reset service not available (is command_mux up?); '
                'the e-stop was not cleared')
            self._reset_deadline = None

    def _write_mute(self, muted):
        """Set the board's mute line (red LED, mic cut) ourselves."""
        try:
            self.mic.write("GPO_WRITE_VALUE", [MUTE_PIN, int(muted)])
        except Exception as e:
            self._note_usb_error(f'mute line write {int(muted)}', e)
            return
        self._stop.wrote(muted, time.monotonic())

    def _on_led_command(self, msg: LedCommand):
        if self.mic is None:
            return
        # Set colour/brightness/speed first, then switch the effect mode. Skip any
        # field whose value is unchanged from the last command so a high-rate
        # colour animation costs a single USB write per frame.
        writes = [
            ("LED_COLOR", int(msg.color)),
            ("LED_BRIGHTNESS", int(msg.brightness)),
            ("LED_SPEED", int(msg.speed)),
            ("LED_EFFECT", int(msg.effect)),
        ]
        for name, value in writes:
            if self._led_last.get(name) == value:
                continue
            try:
                self.mic.write(name, [value])
                self._led_last[name] = value
            except Exception as e:
                self._note_usb_error(f'LED write {name}={value}', e)
                if self.mic is None:
                    return

    def _on_doa_colors(self, msg: UInt32MultiArray):
        if self.mic is None or len(msg.data) != 2:
            return
        value = (int(msg.data[0]), int(msg.data[1]))
        if self._led_last.get("LED_DOA_COLOR") == value:
            return
        try:
            self.mic.write("LED_DOA_COLOR", list(value))
            self._led_last["LED_DOA_COLOR"] = value
        except Exception as e:
            self._note_usb_error(f'LED write LED_DOA_COLOR={value}', e)

    def destroy_node(self):
        if self.mic is not None:
            try:
                self.mic.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ReSpeakerControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
