from alfie_mic.stop_button import CLEAR, HOLD, Presses, REENGAGE, StopButton

POLL_S = 0.02


class Board:
    """The XVF3800's mute button as observed: a flag of its own, copied to the line."""

    def __init__(self):
        self.flag = self.line = False
        self.down = False

    def press(self):
        self.flag = not self.flag
        self.line = self.flag
        self.down = True

    def release(self):
        self.down = False


class Rig:
    """StopButton wired to a simulated board and command_mux, as respeaker_control does."""

    def __init__(self, write_lag=0):
        self.board, self.stop = Board(), StopButton()
        self.write_lag = write_lag  # polls before the board applies our write
        self.writes = []
        self.estopped = False       # command_mux's latch
        self.now = 100.0
        self.reset_owed = False
        self.log = []
        self._mux(False)
        self.poll()

    def _mux(self, estopped):
        self.estopped = estopped
        self._act(self.stop.estop_state(estopped, self.now))

    def _act(self, action):
        if action:
            self.log.append(action)
        if action in (HOLD, REENGAGE):
            self._mux(True)
        elif action == CLEAR:
            self.reset_owed = True
        want = self.stop.line_wanted(self.now, self.reset_owed)
        if want is not None and want != self.stop.line:
            self.writes.append([self.write_lag, want])
            self.stop.wrote(want, self.now)

    def poll(self, seen=True):
        self.now += POLL_S
        for write in self.writes:
            write[0] -= 1
            if write[0] < 0:
                self.board.line = write[1]
        self.writes = [w for w in self.writes if w[0] >= 0]
        if self.reset_owed:         # the reset goes out one poll after the press
            self.reset_owed = False
            self._mux(False)
        if seen:
            self._act(self.stop.reading(self.board.line, self.board.down, self.now))

    def wait(self, seconds=2.0):
        for _ in range(int(seconds / POLL_S)):
            self.poll()

    def press(self, held_s=0.15, seen=True):
        """A press; seen=False: no poll lands while the button is down."""
        self.board.press()
        for _ in range(int(held_s / POLL_S)):
            self.poll(seen)
        self.board.release()
        self.wait()

    def trip(self):
        """An e-stop from elsewhere (tilt, servo fault, joystick)."""
        self._mux(True)
        self.wait()

    def state(self):
        return self.estopped, self.board.line, self.stop.pressed


RUNNING = (False, False, False)
HELD = (True, True, True)           # stopped by a press: LED lit, speaker muted
TRIPPED = (True, True, False)       # stopped from elsewhere: LED lit by us


def test_press_stops_and_next_press_clears():
    rig = Rig()
    assert rig.state() == RUNNING
    rig.press()
    assert rig.state() == HELD
    rig.press()
    assert rig.state() == RUNNING
    assert rig.log == [HOLD, CLEAR]


def test_stop_from_elsewhere_lights_the_led_and_one_press_clears():
    rig = Rig()
    rig.trip()
    assert rig.state() == TRIPPED
    rig.press()     # the board's flag is behind the line: this press leaves the line lit
    assert rig.state() == RUNNING
    assert rig.log == [CLEAR]


def test_presses_keep_working_once_the_boards_flag_is_out_of_step():
    rig = Rig()
    rig.trip()
    rig.press()
    assert rig.board.flag and not rig.board.line        # out of step from here on
    for _ in range(3):
        rig.press()
        assert rig.state() == HELD
        rig.press()
        assert rig.state() == RUNNING
    rig.trip()
    rig.press()
    assert rig.state() == RUNNING


def test_tap_too_short_to_catch_down_still_stops_when_in_step():
    rig = Rig()
    rig.press(held_s=0.04, seen=False)
    assert rig.state() == HELD
    rig.press(held_s=0.04, seen=False)
    assert rig.state() == RUNNING


def test_reset_from_elsewhere_cannot_release_a_pressed_button():
    rig = Rig()
    rig.press()
    rig._mux(False)
    rig.wait()
    assert rig.state() == HELD and rig.log == [HOLD, REENGAGE]


def test_clear_from_elsewhere_turns_our_led_off():
    rig = Rig()
    rig.trip()
    rig._mux(False)
    rig.wait()
    assert rig.state() == RUNNING and rig.log == []


def test_press_right_after_a_trip_takes_the_stop_instead_of_clearing():
    rig = Rig()
    rig._mux(True)      # tripped this instant: the press was on its way to stop
    rig.press()
    assert rig.state() == HELD
    rig.press()
    assert rig.state() == RUNNING


def test_trip_again_right_after_a_clear_relights_the_led():
    rig = Rig()
    rig.trip()
    rig.board.press()
    rig.poll()          # sees the press: asks for the clear
    rig.poll()          # the reset lands...
    rig._mux(True)      # ...and the tilt check trips again at once
    rig.board.release()
    rig.wait()
    assert rig.state() == TRIPPED


def test_clear_that_never_lands_brings_the_led_back():
    rig = Rig()
    rig.trip()
    rig.board.press()
    rig.poll()
    rig.reset_owed = False      # command_mux never answers
    rig.board.release()
    rig.wait()
    assert rig.state() == TRIPPED


def test_found_lit_on_connecting_is_a_held_stop():
    stop = StopButton()
    stop.estop_state(False, 0.0)
    assert stop.reading(True, False, 0.1) == HOLD and stop.pressed


def test_board_that_came_back_dark_does_not_clear():
    rig = Rig()
    rig.press()
    rig.board.flag = rig.board.line = False     # lost power: mute forgotten
    rig.stop.reset()
    rig.wait()
    # Still stopped; no press holds it now, and the LED is lit again by us.
    assert rig.state() == TRIPPED and rig.log == [HOLD]
    rig.press()
    assert rig.state() == RUNNING


def test_our_own_write_read_back_late_is_not_a_press():
    # At a 20 ms poll the board still showed the old level on the next reading.
    for lag in (1, 3, 8):
        rig = Rig(write_lag=lag)
        rig.trip()
        assert rig.state() == TRIPPED and rig.log == []
        rig.press()
        assert rig.state() == RUNNING and rig.log == [CLEAR]
        rig.press()
        assert rig.state() == HELD
        rig.press()
        assert rig.state() == RUNNING


def test_two_signs_of_one_press_count_once():
    presses = Presses()
    assert not presses.update(False, False, 0.00)
    assert presses.update(False, True, 0.02)        # button seen down first...
    assert not presses.update(True, True, 0.04)     # ...then the line it flipped
    assert not presses.update(True, False, 0.20)
    assert presses.update(False, True, 3.00)
