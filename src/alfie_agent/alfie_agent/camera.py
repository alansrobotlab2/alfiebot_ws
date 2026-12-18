"""
camera — the left eye's frames for the language model.

While a conversation is open the latest frame is kept (``Frames.start``), so a
picture that goes along with what someone said costs no wait: it is the view
as they said it. Outside one nothing is subscribed, and ``grab`` subscribes
for the one frame it needs, as `look` always has.

``native`` is the same eye at the camera's own resolution (gstreamer_camera's
``left_native`` stream, which only runs while someone is subscribed): four
times the pixels of the frame everything else uses, for a close-up
(picture.zoom). Asked for one frame at a time.
"""
import threading
import time

from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

TOPIC = 'stereo_camera/left_full/image_raw/compressed'
NATIVE_TOPIC = 'stereo_camera/left_native/image_raw/compressed'
# A kept frame older than this is not "now": wait for the next one instead.
FRESH_S = 0.5


class Frames:
    def __init__(self, node, topic=TOPIC, native_topic=NATIVE_TOPIC):
        self.node = node
        self.topic, self.native_topic = topic, native_topic
        self._lock = threading.Lock()
        self._sub = None
        self._latest = None         # (monotonic time, JPEG bytes)
        self._fresh = threading.Condition(self._lock)

    def _keep(self, msg):
        with self._fresh:
            self._latest = (time.monotonic(), bytes(msg.data))
            self._fresh.notify_all()

    def _subscribe(self, topic, callback):
        return self.node.create_subscription(
            CompressedImage, topic, callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def start(self):
        """Keep the latest frame from now on (a conversation opened)."""
        with self._lock:
            if self._sub is None:
                self._sub = self._subscribe(self.topic, self._keep)

    def stop(self):
        """Stop keeping frames (the conversation is over)."""
        with self._lock:
            sub, self._sub, self._latest = self._sub, None, None
        if sub is not None:
            self.node.destroy_subscription(sub)

    def running(self):
        with self._lock:
            return self._sub is not None

    def latest(self, max_age_s=FRESH_S):
        """The kept frame if it is at most ``max_age_s`` old, else None."""
        with self._lock:
            if self._latest is None or time.monotonic() - self._latest[0] > max_age_s:
                return None
            return self._latest[1]

    def grab(self, timeout_s=2.0):
        """One JPEG of what the eye sees now, or None (not on the executor's
        thread: it waits for a frame the executor delivers)."""
        frame = self.latest()
        if frame is not None:
            return frame
        was_running = self.running()
        self.start()
        try:
            asked = time.monotonic()
            with self._fresh:
                self._fresh.wait_for(
                    lambda: self._latest is not None and self._latest[0] >= asked,
                    timeout_s)
                got = self._latest
            return got[1] if got is not None and got[0] >= asked else None
        finally:
            if not was_running:
                self.stop()

    def native(self, timeout_s=1.5):
        """One JPEG at the camera's own resolution, or None when that stream
        is not there (an older camera node) or does not start in time."""
        got, ready = [], threading.Event()

        def keep(msg):
            got.append(bytes(msg.data))
            ready.set()
        # Reliable: a native frame is some 400 KB, and a best-effort reader
        # loses most messages that size between processes.
        sub = self.node.create_subscription(
            CompressedImage, self.native_topic, keep,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        try:
            return got[0] if ready.wait(timeout_s) else None
        finally:
            self.node.destroy_subscription(sub)
