"""
The reSpeaker's mute button as Alfie's stop button: the decisions, no I/O.

What the button does:
  * pressed while Alfie runs: stop (HOLD). The stop is then held by the
    button: a reset from anywhere else is undone (REENGAGE).
  * pressed while Alfie is stopped, by the button or by anything else (tilt,
    servo fault, joystick): CLEAR.
The red mute LED shows "stopped" either way (line_wanted): respeaker_control
sets the board's mute line itself for a stop that did not come from a press.

How a press is seen (Presses). The board answers a press on its own: it flips
a mute flag it keeps and sets the mute line to match. Once the line has been
set from here, the flag and the line disagree and the next press leaves the
line as it is (seen 2026-12-13, firmware 2.0.6). So there are two signs:
  * the line changed and we did not write it: latched by the board, so a press
    of any length is seen whenever we next look;
  * the button is seen held down: the only sign when the press left the line
    alone, and only seen if we look while it is down.

Only what is seen on one unbroken USB connection counts. The board forgets the
mute when it loses power or re-enumerates, so the first reading after a
(re)connect is a baseline: LED lit means stopped (fail stopped), LED dark
never clears anything.
"""

HOLD = 'hold'           # a press stops Alfie and holds the stop
CLEAR = 'clear'         # a press releases the stop
REENGAGE = 'reengage'   # a held stop was reset from elsewhere: put it back

# The two signs of one press, and a bounce, count once.
DEBOUNCE_S = 0.5
# A press this soon after a stop engaged was meant to stop, not to clear: it
# takes the stop over. (Nobody sees a stop and decides to clear it this fast.)
MIN_HOLD_S = 1.0
# After a press asks for the clear, the latch is still set for a moment; the
# LED stays dark for it this long, then comes back (it did not clear).
CLEAR_SETTLE_S = 1.0
# The board takes a moment to apply a write of the mute line: a reading just
# after one can still show the old level (it did at a 20 ms poll). Until this
# long after our write, a reading that disagrees with it is that, not a press.
WRITE_SETTLE_S = 0.25

NEVER = float('-inf')


class Presses:
    """Each press of the button, once, from readings of the line and the button."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.line = None        # the mute line: as read, or as we wrote it
        self._down = None
        self._last = NEVER
        self._wrote = NEVER

    def wrote(self, line, now):
        """We set the line ourselves: that change is not a press."""
        self.line = bool(line)
        self._wrote = now

    def update(self, line, down, now):
        line, down = bool(line), bool(down)
        if now - self._wrote < WRITE_SETTLE_S:
            line = self.line    # the board may not have applied our write yet
        sign = ((self.line is not None and line != self.line)
                or (down and self._down is False))
        self.line, self._down = line, down
        if not sign or now - self._last < DEBOUNCE_S:
            return False
        self._last = now
        return True


class StopButton:
    def __init__(self):
        self.pressed = None     # the stop is held by a press; None before a reading
        self.estopped = None    # command_mux's latch; None until it says
        self._presses = Presses()
        self._since = None      # when Alfie was first known to be stopped
        self._clear_asked = NEVER

    @property
    def line(self):
        """The mute line as last read or written; None before a reading."""
        return self._presses.line

    def reset(self):
        """The USB handle was (re)opened: the next reading is a baseline."""
        self._presses.reset()

    def wrote(self, line, now):
        self._presses.wrote(line, now)

    def reading(self, line, down, now):
        """The mute line and the button (down = held) as just read.

        Returns HOLD, CLEAR or None.
        """
        baseline = self.line is None
        press = self._presses.update(line, down, now)
        if baseline:
            if line:
                return self._hold(now)
            self.pressed = False
            return None
        if not press:
            return None
        if (self.pressed or self.estopped) and now - self._since >= MIN_HOLD_S:
            self.pressed = False
            self._clear_asked = now
            if not self.estopped:
                self._since = None
            return CLEAR
        return self._hold(now)

    def _hold(self, now):
        self.pressed = True
        if self._since is None:
            self._since = now
        return HOLD

    def estop_state(self, estopped, now):
        """command_mux's latch as just reported. Returns REENGAGE or None."""
        self.estopped = bool(estopped)
        if self.estopped:
            if self._since is None:
                self._since = now
            return None
        self._clear_asked = NEVER       # the clear has landed
        if self.pressed:
            return REENGAGE
        self._since = None
        return None

    def line_wanted(self, now, reset_owed=False):
        """What the mute line should be: high while stopped. None before a reading."""
        if self.line is None:
            return None
        clearing = reset_owed or now - self._clear_asked < CLEAR_SETTLE_S
        return bool(self.pressed or (self.estopped and not clearing))
