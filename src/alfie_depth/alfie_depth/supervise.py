#!/usr/bin/env python3
"""
Run the depth pipeline and start it again whenever it ends or stalls.

    ros2 run alfie_depth depth [launch args, e.g. rate_hz:=5.0]

depth.launch.py shuts itself down when its component container dies (a crash
costs the nvblox map, not the pipeline); this restarts it after RESTART_S.
Ctrl+C (or SIGTERM) stops it for good. Restarts back off if it keeps dying
straight away.

It also watches the pipeline itself (Watch): a launch that stays up without
producing depth is interrupted and started again. That happened 2026-12-09:
after a container crash the new container loaded 3 of its 21 nodes, its
load_node replies to the launch were lost ("failed to send response ...
(timeout)"), and the launch waited for them for good: no depth for 3 hours
with every process alive. Camera frames must be arriving for it to count, so
a camera outage (USB reset, bringup restarting) restarts nothing. Neither does
a GR00T run: stereo_decode publishes nothing while one is in progress (the
policy gets the GPU), and the stall clock starts again when the run ends.
"""
import signal
import subprocess
import sys
import threading
import time

from alfie_bringup.groot_busy import GrootBusy

RESTART_S = 5.0
QUICK_S = 60.0          # a run shorter than this counts as failing to start
MAX_BACKOFF_S = 120.0

# A start is given this long. Depth is normally up in 10-20 s, but nvblox's
# CUDA kernels are compiled for the Orin at load when they are not in the
# depth container's kernel cache (first start, or after a CUDA driver update):
# that start took 156 s on 2026-12-11, and the old 90 s grace killed such
# starts just before they would have worked.
GRACE_S = 180.0
STALL_S = 45.0          # camera frames this long with no depth: stalled
INPUT_GAP_S = 2.0       # no camera frame for this long: the camera is out
MAX_GRACE_S = 900.0     # stalled starts in a row double the grace up to this
STOP_WAIT_S = 30.0      # after SIGINT, before SIGTERM / SIGKILL

DEPTH_TOPIC = '/alfie/depth/depth'
GROOT_CLIENT = '/alfie/groot_client'
CAMERA_TOPIC = '/alfie/stereo_camera/left_{stream}/image_raw/compressed'


class Watch:
    """Decides when a running launch has stalled. Times are monotonic seconds.

    Stalled: the launch has been up for the grace period, camera frames have
    arrived without a gap for ``stall_s``, and no depth came in that time.
    Each stalled start in a row doubles the grace (a pipeline that cannot
    work, say a missing engine, is not restarted every two minutes for
    good); a depth message puts it back. While a GR00T run is in progress
    (``groot_activate`` / ``groot_status``) depth is paused on purpose: never
    stalled, and the ``stall_s`` wait starts over when the run ends."""

    def __init__(self, grace_s=GRACE_S, stall_s=STALL_S, input_gap_s=INPUT_GAP_S,
                 max_grace_s=MAX_GRACE_S):
        self.base_grace_s, self.max_grace_s = grace_s, max_grace_s
        self.stall_s, self.input_gap_s = stall_s, input_gap_s
        self.grace_s = grace_s
        self._lock = threading.Lock()
        self.started = self.input_since = self.last_input = self.last_output = None
        self._groot = GrootBusy()
        self._groot_over = None    # when the last GR00T run was seen to end

    def groot_activate(self, value, now):
        """groot_client/activate (Bool)."""
        with self._lock:
            self._groot.on_activate(value, now)

    def groot_status(self, text, now):
        """groot_client/status (JSON String)."""
        with self._lock:
            self._groot.on_status(text, now)

    def start(self, now):
        """A launch was started."""
        with self._lock:
            self.started = now
            self.input_since = self.last_input = self.last_output = None

    def camera(self, now):
        """A camera frame arrived."""
        with self._lock:
            if self.last_input is None or now - self.last_input > self.input_gap_s:
                self.input_since = now
            self.last_input = now

    def depth(self, now):
        """A depth image arrived."""
        with self._lock:
            self.last_output = now
            self.grace_s = self.base_grace_s

    def stalled(self, now):
        """Why the launch should be restarted, or None."""
        with self._lock:
            if self.started is None or now - self.started < self.grace_s:
                return None
            if self._groot.busy(now):
                self._groot_over = now                   # paused on purpose
                return None
            if self.last_input is None or now - self.last_input > self.input_gap_s:
                return None                              # no camera: not the pipeline's fault
            if now - self.input_since < self.stall_s:
                return None
            since = max(self.last_output or self.started, self.started,
                        self._groot_over or self.started)
            if now - since < self.stall_s:
                return None
            seen = 'no depth yet' if self.last_output is None \
                else f'no depth for {now - self.last_output:.0f} s'
            return (f'{seen}, {now - self.started:.0f} s after the start, with camera '
                    f'frames arriving for {now - self.input_since:.0f} s')

    def restarted(self):
        """The launch was interrupted as stalled: wait longer next time."""
        with self._lock:
            self.grace_s = min(self.grace_s * 2, self.max_grace_s)


def stream_of(argv):
    """The launch's ``stream`` argument (default full)."""
    for a in argv:
        if a.startswith('stream:='):
            return a.split(':=', 1)[1]
    return 'full'


def listen(watch, stream):
    """Feed ``watch`` from the camera and depth topics on a background thread.
    Returns a function that stops it, or None when ROS is not usable here (the
    supervisor then only restarts a launch that ends)."""
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage, Image
        from std_msgs.msg import Bool, String
        context = rclpy.Context()
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('depth_supervisor', namespace='/alfie/depth', context=context)
        # raw: the bytes are not decoded, only their arrival counts. Measured
        # 2026-12-09: 2.7 % of a core for depth, 3.9 % for the camera's JPEGs.
        # stereo_decode's small camera_info would be cheaper (1.9 %) but then
        # a dead stereo_decode would look like a camera outage.
        node.create_subscription(Image, DEPTH_TOPIC,
                                 lambda m: watch.depth(time.monotonic()),
                                 qos_profile_sensor_data, raw=True)
        node.create_subscription(CompressedImage, CAMERA_TOPIC.format(stream=stream),
                                 lambda m: watch.camera(time.monotonic()),
                                 qos_profile_sensor_data, raw=True)
        ctl = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Bool, f'{GROOT_CLIENT}/activate',
                                 lambda m: watch.groot_activate(m.data, time.monotonic()), ctl)
        node.create_subscription(String, f'{GROOT_CLIENT}/status',
                                 lambda m: watch.groot_status(m.data, time.monotonic()), ctl)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
    except Exception as e:                               # noqa: BLE001
        print(f'[depth] no stall watch ({type(e).__name__}: {e})', flush=True)
        return None

    def spin():
        try:
            executor.spin()
        except Exception:                                # noqa: BLE001
            pass                                         # shut down under it

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()

    def stop():
        try:
            executor.shutdown(timeout_sec=1.0)
            thread.join(2.0)
            node.destroy_node()
            rclpy.shutdown(context=context)
        except Exception:                                # noqa: BLE001
            pass
    return stop


def interrupt(child, wait_s=STOP_WAIT_S):
    """Stop the launch: SIGINT (it takes its processes down), then harder."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if child.poll() is not None:
            return
        child.send_signal(sig)
        try:
            child.wait(timeout=wait_s)
        except subprocess.TimeoutExpired:
            pass


def main():
    stop = {'now': False}
    child = {'p': None}

    def on_signal(signum, frame):
        stop['now'] = True
        if child['p'] is not None and child['p'].poll() is None:
            child['p'].send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    cmd = ['ros2', 'launch', 'alfie_depth', 'depth.launch.py'] + sys.argv[1:]
    watch = Watch()
    stop_listening = listen(watch, stream_of(sys.argv[1:]))
    delay, runs = RESTART_S, 0
    while not stop['now']:
        runs += 1
        started = time.monotonic()
        print(f'[depth] start #{runs}: {" ".join(cmd)}', flush=True)
        child['p'] = subprocess.Popen(cmd)
        watch.start(started)
        why = None
        while child['p'].poll() is None and not stop['now']:
            time.sleep(0.5)
            why = stop_listening and watch.stalled(time.monotonic())
            if why:
                print(f'[depth] stalled: {why}; restarting the launch', flush=True)
                watch.restarted()
                interrupt(child['p'])
                break
        code = child['p'].wait()
        ran = time.monotonic() - started
        if stop['now']:
            break
        delay = RESTART_S if ran > QUICK_S else min(delay * 2, MAX_BACKOFF_S)
        print(f'[depth] launch ended (code {code}) after {ran:.0f} s; '
              f'restarting in {delay:.0f} s', flush=True)
        end = time.monotonic() + delay
        while not stop['now'] and time.monotonic() < end:
            time.sleep(0.2)
    if stop_listening:
        stop_listening()
    print('[depth] stopped', flush=True)


if __name__ == '__main__':
    main()
