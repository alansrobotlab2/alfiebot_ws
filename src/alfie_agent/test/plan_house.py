"""A pretend house for plans: the real Body, errands, skills, tools, PlanRunner
and AgentNode turn code, on a fake ROS node and a fake map. Used by test_plan.py
with a scripted model and by eval/plan_eval.py (--only walk) with the real one."""
import threading
import time

from test_errand import FakeWorld
from test_robot_tools import FakeNode

from alfie_agent import errand, harness, tools
from alfie_agent.agent_node import _PlanAct, AgentNode
from alfie_agent.body import Body
from alfie_agent.convlog import ConvLog
from alfie_agent.prefetch import Prefetcher
from alfie_agent.skills import SkillRegistry
from alfie_nav.places import PlaceStore


class House(FakeWorld):
    """FakeWorld plus the few things Body asks of navigation; each drive takes
    ``drive_s`` and is refused for places in ``closed``."""

    drive_s = 0.05

    def go(self, x, y, yaw, cancelled, near=None):
        end = time.monotonic() + self.drive_s
        while time.monotonic() < end:
            if cancelled():
                return 'cancelled'
            time.sleep(0.01)
        return super().go(x, y, yaw, cancelled)

    def at(self):
        return self.places.nearest(*self.robot[:2])[0]


class Agent:
    """The parts of AgentNode a plan uses, with its real methods."""

    _plan_turn = AgentNode._plan_turn
    _start_plan = AgentNode._start_plan
    _work_through = AgentNode._work_through
    _skip_step = AgentNode._skip_step
    _cancel_plan = AgentNode._cancel_plan
    _seeing_line = staticmethod(AgentNode._seeing_line)
    _state = AgentNode._state
    _held, _quiet_until, quiet_during_groot = None, 0.0, True
    night_ctl = AgentNode.night_ctl     # no night runner: its stop does nothing

    def __init__(self, tmp, llm, system_prompt='SYS', things=None, places=None, look=None):
        self.said, self.lines = [], []
        self.node = FakeNode()
        store = PlaceStore(tmp / 'home.places.json')
        for name, xy in (places or {'office': (0.0, 0.0), 'kitchen': (0.0, 6.0),
                                    'lounge': (6.0, 0.0), 'family room': (6.0, 6.0)}).items():
            store.add(name, *xy, 0.0)
        self.house = House(store, beings=things or [])
        self.estop = False
        self.body = Body(self.node, announce=self._announce, estopped=lambda: self.estop)
        self.body.head_enabled = False
        self.body.attach_navigation(
            self.house, self.house,
            detect=lambda prompt, threshold: (look or (lambda at: {'detections': []}))(
                self.house.at()))
        self.body.start_hold = self._hold
        self.skills = SkillRegistry()
        self.looks = []

        def see(prompt=None, threshold=None):
            self.looks.append((self.house.at(), prompt))
            return (look or (lambda at: {'detections': []}))(self.house.at())
        tools.configure(str(tmp), body=self.body, skills=self.skills, see_detect=see)
        tools.plan.configure({'start': self._start_plan, 'skip': self._skip_step,
                              'cancel': self._cancel_plan,
                              'current': lambda: self.body.plan
                              if self.body.plan_running() else None})
        self._tool_specs = tools.list_tools()
        self.system_prompt, self.llm, self.max_tool_iters = system_prompt, llm, 4
        self.prefetcher = Prefetcher(skills=self.skills)
        self.planlog = ConvLog(tmp / 'log', keep_days=0)
        self._lock, self._turn, self._step_turn = threading.Lock(), 1, 0
        self._llm_ready, self._estopped = True, False
        self._turn_running = self._speaking = self._paused = self._vad_speech = False
        self._announcements, self._audio_due = [], 0.0
        self._active_text, self._active_who = '', None

    def _hold(self):
        self.body._hold = {'stop': threading.Event(), 'grip': [0.0, 0.4], 'joints': [0.0] * 12}
        return 'ok'

    def _announce(self, text):
        self.said.append(text)

    def publish_generating(self, value):
        pass

    def _in_view(self):
        return [], 0

    def _pets_in_view(self):
        return [], {}

    def _groot_quiet(self):
        return False

    def _is_current(self, turn):
        with self._lock:
            return turn == self._turn

    def get_logger(self):
        agent = self

        class Log:
            def info(self, text, **kw):
                agent.lines.append(text)
            warn = error = info
        return Log()

    # --- driving it ---

    def ask(self, request, steps, who='Alan'):
        self._active_text = request
        self._active_who = type('Who', (), {'name': who})()
        return self._start_plan(steps)

    def someone_speaks(self):
        with self._lock:
            self._turn += 1

    def wait(self, seconds=20.0):
        """Until the plan is over; True if it is."""
        end = time.monotonic() + seconds
        while self.body.plan is not None and time.monotonic() < end:
            time.sleep(0.02)
        return self.body.plan is None


def quick(monkeypatch=None):
    """No real-time pauses between steps."""
    _PlanAct.QUIET_S = 0.02
    errand.LISTEN_S = errand.HAND_OVER_S = 0.05


__all__ = ['Agent', 'House', 'harness', 'quick']
