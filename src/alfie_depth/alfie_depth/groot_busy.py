"""Whether a GR00T run is in progress, from the GR00T client's topics.

The stereo network and the GR00T policy share the Orin's GPU. When a depth
frame's inference overlaps a GR00T request, the request comes back late:
measured 2026-12-11, GR00T round trips (median / p90) were 131 / 157 ms with no
depth, 170 / 189 ms beside ESS at 10 Hz, and 151 / 247 ms beside
Fast-FoundationStereo at only 1 Hz (one request in five overlaps a frame).
stereo_decode therefore slows down while GR00T drives the robot.

Signals: ``/alfie/groot_client/activate`` (Bool) starts or stops a run at
once; ``/alfie/groot_client/status`` (JSON String, 1 Hz, ``"active"``) also
ends it when the run stops by itself (task done, e-stop, takeover). A status
saying inactive right after an activation is ignored (it may predate it), and
without status for ``STATUS_TIMEOUT_S`` the client is gone: not busy.
"""
import json

ACTIVATE_HOLD_S = 2.5     # status older than the activation can still arrive
STATUS_TIMEOUT_S = 5.0    # status is 1 Hz


class GrootBusy:
    def __init__(self):
        self.active = False
        self._activated_at = None
        self._status_at = None

    def on_activate(self, value, now):
        self.active = bool(value)
        self._activated_at = now if value else None

    def on_status(self, text, now):
        try:
            active = bool(json.loads(text).get('active', False))
        except (ValueError, AttributeError):
            return
        self._status_at = now
        if not active and self._activated_at is not None \
                and now - self._activated_at < ACTIVATE_HOLD_S:
            return
        self.active = active
        if not active:
            self._activated_at = None

    def busy(self, now):
        if not self.active:
            return False
        heard = [t for t in (self._status_at, self._activated_at) if t is not None]
        if not heard or now - max(heard) > STATUS_TIMEOUT_S:
            self.active = False
            return False
        return True
