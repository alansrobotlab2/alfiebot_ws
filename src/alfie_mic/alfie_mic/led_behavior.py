"""
led_behavior node — maps robot conversation state to the reSpeaker LED ring.

Keeps respeaker_control a pure USB driver: this node only decides *what* the
ring should show and publishes LedCommand; respeaker_control owns the USB writes.

A wake/stop detection briefly flashes the whole ring (green for a wake word
and for a conversation the agent opened another way: a wave, a greeting, a
question of his own; red for "stop" and for a conversation the agent closed on an end word such as
"thanks" or "goodbye"), overlaid on top of the current state.

State priority (highest first):
  ESTOP     (command_mux latched) -> solid red, overrides everything
  SPEAKING  (tts is talking)      -> cyan amplitude pulse
  THINKING  (llm is generating)   -> animated cyan<->green crossfade breath
  BOOT_INIT (robot_init moving)   -> amber breath
  BOOT_GROOT (GR00T loading)      -> magenta breath, slower
  BOOT_FAILED (robot_init failed) -> solid orange, until robot_init is rerun
  ENGAGED   (conversation open)   -> DOA follow in green: just talk, no wake
                                     word needed (the agent's `conversation/open`)
  LISTENING (resting/default)     -> DOA follow in dim blue: say the wake word
  IDLE      (no activity for a while) -> dim solid

THINKING is a host-driven animation: the ring can only show one colour at a
time (no per-pixel control on the XVF3800), so we stream LED_COLOR at FRAME_HZ to
crossfade the whole ring cyan<->green. respeaker_control only issues a USB write
for the field that changed, so this costs ~one transfer per frame.

The BOOT states come from robot_init's latched `bringup/state`; 'ready' ends
them with a green flash. With no robot_init (launch_init:=false) nothing is
published and the ring starts straight in LISTENING.

Inputs: `speaking` (Speaking) from TTS, `generating` (Bool) and
`conversation/open` (Bool, latched + 1 Hz) from the agent, `bringup/state`
(String) from robot_init.
Output: `respeaker/led_command` (LedCommand) to respeaker_control, and
`respeaker/led_doa_colors` (UInt32MultiArray [base, pointer]) for the two DOA
states — the firmware's DOA mode ignores LedCommand.color. Static states publish
on change (plus a periodic refresh); THINKING publishes every frame.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)

from std_msgs.msg import Bool, Float32, String, UInt32MultiArray
from alfie_msgs.msg import LedCommand, Speaking

# LedCommand.effect values (see LedCommand.msg / xvf3800 LED_EFFECT).
EFFECT_OFF, EFFECT_BREATH, EFFECT_RAINBOW, EFFECT_SOLID, EFFECT_DOA, EFFECT_RING = range(6)

# ======================= LED appearance — tweak these =======================
# Colours are (R, G, B), 0-255. Brightness for the animated states caps at
# LED_MAX so the ring isn't harsh. Effect modes are the firmware values above.

FRAME_HZ = 30.0         # animation / update rate
IDLE_TIMEOUT_S = 30.0   # drop to IDLE after this long with no speaking/thinking
REFRESH_S = 5.0         # re-publish a static state periodically (driver re-sync)
LED_MAX = 191           # peak channel value for animated states (75% of 255)

# --- Wake / barge-in flash: a brief full-ring flash over the current state ---
FLASH_DURATION_S = 0.45           # how long the flash holds
WAKE_FLASH_COLOR = (0, 255, 0)    # green: a wake word was heard (hey alfie / alfie)
BARGE_FLASH_COLOR = (255, 0, 0)   # red: a cancel / barge-in (stop, energy barge-in)
# Detection keys that use BARGE_FLASH_COLOR. 'closed' comes from the agent: an
# end word ("thanks", "goodbye", "not you") closed the conversation.
CANCEL_KEYS = {'stop', 'bargein', 'closed'}

# --- THINKING: whole ring crossfades between two colours (green reserved for wake) ---
THINK_PERIOD_S = 1.0              # seconds per full A -> B -> A cycle
THINK_COLOR_A = (0, 255, 255)     # cyan
THINK_COLOR_B = (128, 0, 255)     # purple
THINK_BRIGHTNESS = LED_MAX        # peak brightness of the crossfade (0-255)

# --- SPEAKING: ring holds a colour whose brightness tracks the live TTS amplitude ---
SPK_COLOR = (0, 255, 255)         # cyan base (brightness follows the voice envelope)
SPK_MAX_BRIGHT = LED_MAX          # brightest, on the loudest syllable
SPK_MIN_BRIGHT = 25               # floor so the ring never blacks out between words
SPK_GAIN = 4.0                    # RMS -> 0..1 (speech RMS is small)
SPK_RELEASE = 0.08                # envelope decay per frame (~0.4 s fall at 30 Hz)
SPK_LEVEL_TIMEOUT_S = 0.3         # treat level as 0 if no update for this long

# --- Bringup (robot_init's bringup/state): breath while starting, flash when ready ---
BOOT_INIT_COLOR = (255, 110, 0)   # amber: head, arms and back homing
BOOT_INIT_PERIOD_S = 2.0
BOOT_GROOT_COLOR = (200, 0, 255)  # magenta: motion done, GR00T server loading
BOOT_GROOT_PERIOD_S = 3.0
BOOT_MIN_BRIGHT = 15              # breath floor
BOOT_MAX_BRIGHT = LED_MAX         # breath peak
BOOT_FAILED_COLOR = (255, 50, 0)  # orange (e-stop red still wins when latched)
READY_FLASH_COLOR = (0, 255, 0)   # green: everything is up
READY_FLASH_S = 1.0

# --- DOA follow: (ring colour away from the speaker, pointer colour), 0x00RRGGBB ---
# LISTENING is the firmware's own default pair, so the resting look is unchanged.
DOA_COLORS = {
    'LISTENING': (0x002040, 0x00C066),   # dim blue ring, teal pointer: say the wake word
    'ENGAGED':   (0x003008, 0x00FF40),   # green ring, bright green pointer: just talk
}
# `conversation/open` is repeated every second; without one for this long the
# agent is gone and the ring must not keep showing ENGAGED.
ENGAGED_TIMEOUT_S = 3.0

# --- ESTOP: solid red while the command_mux is latched, above every other state ---
ESTOP_COLOR = (255, 0, 0)
ESTOP_BRIGHTNESS = 255
# ============================================================================


def _pack(rgb):
    """(R, G, B) 0-255 -> 0x00RRGGBB int for LedCommand.color."""
    r, g, b = rgb
    return (int(r) << 16) | (int(g) << 8) | int(b)

# Static looks: (effect, brightness, speed, color 0x00RRGGBB), published on change.
STATE_LED = {
    'ESTOP':     (EFFECT_SOLID, ESTOP_BRIGHTNESS, 0, _pack(ESTOP_COLOR)),
    'LISTENING': (EFFECT_DOA,   40, 0, 0x0000FF),   # ring follows the speaker
    'ENGAGED':   (EFFECT_DOA,   90, 0, 0x00FF40),   # same, in green (DOA_COLORS)
    'IDLE':      (EFFECT_SOLID,  10, 0, 0x101010),  # dim resting glow
    'BOOT_FAILED': (EFFECT_SOLID, 255, 0, _pack(BOOT_FAILED_COLOR)),
}
# bringup/state value -> ring state while it is the latest one
BOOT_STATES = {'initializing': 'BOOT_INIT', 'waiting_groot': 'BOOT_GROOT',
               'failed': 'BOOT_FAILED'}


class LedBehavior(Node):
    def __init__(self):
        super().__init__('led_behavior')

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        # respeaker_control subscribes RELIABLE, so the LED publisher must be
        # RELIABLE too (a BEST_EFFORT pub -> RELIABLE sub is QoS-incompatible and
        # delivers nothing). The speaking/generating subs stay BEST_EFFORT to
        # match the TTS/agent publishers.
        led_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.led_pub = self.create_publisher(LedCommand, 'respeaker/led_command', led_qos)
        self.doa_colors_pub = self.create_publisher(
            UInt32MultiArray, 'respeaker/led_doa_colors', led_qos)
        self.create_subscription(Speaking, 'speaking', self.on_speaking, qos)
        self.create_subscription(Bool, 'generating', self.on_generating, qos)
        self.create_subscription(Float32, 'tts/level', self.on_level, qos)
        # wakeword_node publishes RELIABLE, so match it for the detection flash.
        self.create_subscription(String, 'wakeword/detection', self.on_detection, led_qos)
        # command_mux publishes estop_state latched, so a node started while the
        # robot is already stopped still picks up the red ring.
        estop_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Bool, 'estop_state', self.on_estop_state, estop_qos)
        # robot_init latches its progress (same QoS as estop_state).
        self.create_subscription(String, 'bringup/state', self.on_bringup_state, estop_qos)
        self.boot_state = None  # BOOT_* ring state, None once ready / without robot_init
        # The agent's conversation window (latched, and repeated every second).
        self.create_subscription(Bool, 'conversation/open', self.on_conversation_open,
                                 estop_qos)
        self.conversation_open = False
        self._open_ts = 0.0

        self.estopped = False
        self.speaking = False
        self.generating = False
        self._last_state = None
        self._last_publish = None
        self._anim_t0 = time.monotonic()
        self._last_activity = self.get_clock().now()
        # Speaking-pulse envelope follower state.
        self._spk_raw = 0.0
        self._spk_ts = 0.0
        self._spk_env = 0.0
        # Wake/stop flash overlay state.
        self._flash_until = 0.0
        self._flash_color = WAKE_FLASH_COLOR
        self._flashing = False

        self.create_timer(1.0 / FRAME_HZ, self._tick)
        self.get_logger().info('LedBehavior initialized.')

    def on_speaking(self, msg):
        self.speaking = msg.is_speaking
        if msg.is_speaking:
            self._mark_active()

    def on_generating(self, msg):
        self.generating = msg.data
        if msg.data:
            self._mark_active()

    def on_conversation_open(self, msg):
        self.conversation_open = bool(msg.data)
        self._open_ts = time.monotonic()
        if msg.data:
            self._mark_active()

    def on_level(self, msg):
        self._spk_raw = msg.data
        self._spk_ts = time.monotonic()

    def on_detection(self, msg):
        # Flash green on a wake word, red on a cancel / barge-in / closed conversation.
        key = (msg.data or '').strip()
        self._flash_color = BARGE_FLASH_COLOR if key in CANCEL_KEYS else WAKE_FLASH_COLOR
        self._flash_until = time.monotonic() + FLASH_DURATION_S
        self._mark_active()

    def on_estop_state(self, msg):
        if msg.data != self.estopped:
            self.get_logger().warn(
                f'e-stop {"engaged" if msg.data else "cleared"} — ring '
                f'{"-> red" if msg.data else "released"}')
        self.estopped = msg.data

    def on_bringup_state(self, msg):
        state = (msg.data or '').strip()
        self.get_logger().info(f'bringup state: {state}')
        if state == 'ready' and self.boot_state is not None:
            self._flash_color = READY_FLASH_COLOR
            self._flash_until = time.monotonic() + READY_FLASH_S
        self.boot_state = BOOT_STATES.get(state)
        self._mark_active()  # LISTENING after boot, not IDLE

    def _mark_active(self):
        self._last_activity = self.get_clock().now()

    def _desired_state(self):
        if self.estopped:
            return 'ESTOP'
        if self.speaking:
            return 'SPEAKING'
        if self.generating:
            return 'THINKING'
        if self.boot_state is not None:
            return self.boot_state
        if self.conversation_open and \
                time.monotonic() - self._open_ts < ENGAGED_TIMEOUT_S:
            return 'ENGAGED'
        idle_for = (self.get_clock().now() - self._last_activity).nanoseconds / 1e9
        if idle_for > IDLE_TIMEOUT_S:
            return 'IDLE'
        return 'LISTENING'

    def _tick(self):
        # Wake/stop flash overrides everything for its brief duration -- except
        # an e-stop, which must never be masked by a wake word landing while the
        # robot is latched.
        if not self.estopped and time.monotonic() < self._flash_until:
            self._publish(EFFECT_SOLID, 255, 0, _pack(self._flash_color))
            self._flashing = True
            return
        if self._flashing:
            self._flashing = False
            self._last_state = None   # force the underlying state to re-publish

        state = self._desired_state()
        changed = state != self._last_state
        if changed:
            self.get_logger().info(f'LED state -> {state}')
            self._last_state = state
            self._anim_t0 = time.monotonic()

        if state == 'THINKING':
            self._animate_thinking()
        elif state == 'SPEAKING':
            self._animate_speaking()
        elif state == 'BOOT_INIT':
            self._animate_breath(BOOT_INIT_COLOR, BOOT_INIT_PERIOD_S)
        elif state == 'BOOT_GROOT':
            self._animate_breath(BOOT_GROOT_COLOR, BOOT_GROOT_PERIOD_S)
        else:
            # Static state: publish on change or periodic refresh only.
            stale = (self._last_publish is None or
                     (time.monotonic() - self._last_publish) >= REFRESH_S)
            if changed or stale:
                effect, brightness, speed, color = STATE_LED[state]
                if state in DOA_COLORS:
                    colors = UInt32MultiArray()
                    colors.data = list(DOA_COLORS[state])
                    self.doa_colors_pub.publish(colors)
                self._publish(effect, brightness, speed, color)

    def _animate_thinking(self):
        # Crossfade A <-> B, scaled to THINK_BRIGHTNESS.
        t = time.monotonic() - self._anim_t0
        p = (1 - math.cos(2 * math.pi * t / THINK_PERIOD_S)) / 2  # 0=A .. 1=B .. 0
        s = THINK_BRIGHTNESS / 255.0
        rgb = tuple(int((a + (b - a) * p) * s)
                    for a, b in zip(THINK_COLOR_A, THINK_COLOR_B))
        self._publish(EFFECT_SOLID, 255, 0, _pack(rgb))

    def _animate_breath(self, color, period):
        # Whole ring in one colour, brightness easing BOOT_MIN..BOOT_MAX..BOOT_MIN.
        t = time.monotonic() - self._anim_t0
        p = (1 - math.cos(2 * math.pi * t / period)) / 2
        bright = BOOT_MIN_BRIGHT + (BOOT_MAX_BRIGHT - BOOT_MIN_BRIGHT) * p
        s = bright / (max(color) or 1)
        self._publish(EFFECT_SOLID, 255, 0, _pack(tuple(int(c * s) for c in color)))

    def _animate_speaking(self):
        # Envelope follower over the live TTS level: instant attack, slow release.
        now = time.monotonic()
        target = self._spk_raw if (now - self._spk_ts) < SPK_LEVEL_TIMEOUT_S else 0.0
        scaled = min(1.0, target * SPK_GAIN)
        if scaled > self._spk_env:
            self._spk_env = scaled
        else:
            self._spk_env = max(scaled, self._spk_env - SPK_RELEASE)
        # Scale SPK_COLOR so its brightest channel rides SPK_MIN..SPK_MAX with the voice.
        bright = SPK_MIN_BRIGHT + (SPK_MAX_BRIGHT - SPK_MIN_BRIGHT) * self._spk_env
        peak = max(SPK_COLOR) or 1
        s = bright / peak
        rgb = tuple(int(c * s) for c in SPK_COLOR)
        self._publish(EFFECT_SOLID, 255, 0, _pack(rgb))

    def _publish(self, effect, brightness, speed, color):
        msg = LedCommand()
        msg.effect = effect
        msg.brightness = brightness
        msg.speed = speed
        msg.color = color
        self.led_pub.publish(msg)
        self._last_publish = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = LedBehavior()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
