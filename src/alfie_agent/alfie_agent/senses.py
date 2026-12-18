"""
senses — what Alfie does about sounds and body language (alfie_senses).

  * Sounds (``sound_events``): every event is kept for the ``heard`` tool
    and turns the head toward it when the head is free. The urgent ones
    (smoke alarm, beeping alarm, breaking glass, a scream) are announced at
    once, and sent to ``notify`` (the optional push hook); the doorbell, a
    knock, a crying baby, a ringing phone are announced when Alfie is free;
    the rest (barking, a beeping timer, running water) are only noted. With a
    map the direction is told as a place: "toward the kitchen".
  * A raised or waving hand, while Alfie is free: "Yes, Alan?" with the
    listening window open, and with ``wave_action: come`` (the default) he
    drives over first (the come_here errand, aimed at that person), with the
    listening window opened as he sets off. When he answers where he is, he
    waves back (the ``wave`` gesture).
  * Someone lying down for LYING_CHECK_S: "Alan, are you OK?". An answer
    that sounds fine ends it; one that asks for help, or no answer twice,
    raises the alarm: announced three times and sent to ``notify``.

Everything ROS is injected (see agent_node._attach_senses), so this is tested
without it.
"""
import math
import re
import threading
import time
from collections import deque

from alfie_agent.errand import normalize

ANNOUNCE_NOW = ('smoke_alarm', 'alarm_beeping', 'glass_break', 'scream')
ANNOUNCE_WHEN_FREE = ('doorbell', 'knock', 'baby_cry', 'phone_ring')
DOOR = ('doorbell', 'knock')
DOOR_GO_SCORE = 0.5          # surer than this to set off unasked: fireworks scored 0.4
SAY = {
    'doorbell': "Someone's at the door, I heard the doorbell",
    'knock': 'I heard knocking',
    'dog_bark': 'I hear barking',
    'smoke_alarm': 'I hear a smoke alarm',
    'alarm_beeping': 'I hear an alarm beeping, maybe a smoke alarm',
    'glass_break': 'I heard glass breaking',
    'baby_cry': 'I hear a baby crying',
    'scream': 'I heard someone scream',
    'phone_ring': "There's a phone ringing",
    'appliance_beep': 'Something is beeping, maybe a timer',
    'water_running': "I've heard water running for a while",
}
WHEN_FREE_STALE_S = 30.0
WAVE_COOLDOWN_S = 30.0       # the same track
WAVE_ANY_COOLDOWN_S = 20.0   # anyone: track ids change, and one "Yes?" is enough
LYING_CHECK_S = 4.0
LYING_RECHECK_S = 600.0      # after "I'm fine", leave them be this long
ANSWER_S = 10.0
DIRECTION_DEG = 35.0         # a place within this of a sound's bearing is "toward" it
FINE = re.compile(r"\b(fine|ok(ay)?|alright|all right|good|yes|yeah|yep|resting|relaxing|"
                  r"just lying|stretching|napping|sleeping|i'?m great)\b")
HELP = re.compile(r"\b(help|hurt|fell|fallen|can'?t get up|call|ambulance|pain|no)\b")


def direction_words(bearing):
    """Body-relative bearing (rad, CCW+) as words."""
    deg = math.degrees(math.atan2(math.sin(bearing), math.cos(bearing)))
    if abs(deg) <= 30:
        return 'in front of me'
    if abs(deg) >= 150:
        return 'behind me'
    return 'to my left' if deg > 0 else 'to my right'


def toward_place(bearing, pose, places, here=None):
    """The place lying in direction ``bearing`` (body-relative) from ``pose``
    (map x, y, yaw), nearest first: places = {name: [(x, y, yaw), ...]}."""
    if pose is None:
        return None
    heading = pose[2] + bearing
    best = None
    for name, spots in places.items():
        if not spots or name == here:
            continue
        x, y = spots[0][0], spots[0][1]
        d = math.hypot(x - pose[0], y - pose[1])
        if d < 1.0 or d > 12.0:
            continue
        off = abs(math.degrees(math.remainder(math.atan2(y - pose[1], x - pose[0]) - heading,
                                              2 * math.pi)))
        if off <= DIRECTION_DEG and (best is None or d < best[0]):
            best = (d, name)
    return best[1] if best else None


def classify_answer(text):
    """'fine' | 'help' | None (no answer / unclear)."""
    t = normalize(text or '')
    if not t:
        return None
    if HELP.search(t) and not re.search(r"\bno,? (i'?m|it'?s) (fine|ok)", t):
        return 'help'
    if FINE.search(t):
        return 'fine'
    return 'help' if len(t.split()) <= 2 else None


class Senses:
    """``announce(text, listen=False, urgent=False)``; ``idle()`` -> bool;
    ``look(bearing)`` turns the head toward a body bearing if it is free;
    ``where()`` -> (pose, {place: spots}, current place) or None;
    ``come(caller)`` starts the come_here errand -> result dict;
    ``ask(question, seconds)`` -> answer text, '' (none) or None (busy);
    ``notify(text)`` pushes a message (or only logs); ``door()`` -> 'offer',
    'go' or None: what to do about someone at the door; ``check_door(heard)``
    starts the check_door errand -> result dict."""

    def __init__(self, *, announce, idle, look, where, come, ask, notify, log,
                 wave_action='come', ack=None, clock=time.monotonic, gesture=None,
                 door=None, check_door=None):
        self.announce, self.idle, self.look, self.where = announce, idle, look, where
        self.come, self.ask, self.notify, self.log = come, ask, notify, log
        self.wave_action, self.ack, self.clock = wave_action, ack, clock
        self.door, self.check_door = door, check_door
        self.gesture = gesture             # (name) -> None, fire and forget
        self.events = deque(maxlen=50)       # (wall time, label, words, score)
        self.pending = []                    # (monotonic, text, note) to say when free
        self._waves = {}                     # track -> last handled
        self._last_wave = -math.inf          # any track
        self._lying = {}                     # track -> first seen lying (monotonic)
        self._checked = {}                   # track -> monotonic of last check
        self._checking = False
        self._lock = threading.Lock()

    # --- sounds -------------------------------------------------------------------

    def on_sound(self, label, score, bearing=None):
        where = None
        if bearing is not None:
            got = self.where()
            if got is not None:
                pose, places, here = got
                place = toward_place(bearing, pose, places, here)
                where = f'toward the {place}' if place else None
            where = where or direction_words(bearing)
            self.look(bearing)
        text = SAY.get(label, f'I heard {label.replace("_", " ")}') + \
            (f', {where}' if where else '')
        self.events.append((time.time(), label, where, float(score)))
        self.log(f'sound: {label} ({score:.2f}) {where or ""}')
        if label in ANNOUNCE_NOW:
            self.announce(text + '!', urgent=True)
            self.notify(text)
        elif label in ANNOUNCE_WHEN_FREE:
            note = None
            text += '.'
            if label in DOOR and self.door is not None:
                text, note = self._at_the_door(label, score, text)
                if text is None:           # already said, and on his way
                    return
            with self._lock:
                self.pending.append((self.clock(), text, note))

    def _at_the_door(self, label, score, text):
        """(what to say, what a yes would mean) about a knock or the doorbell."""
        do = self.door()
        if do == 'go' and score >= DOOR_GO_SCORE and self.idle() \
                and 'error' not in self.check_door(label):
            self.announce(text + " I'll go and look.")
            return None, None
        if do is None:
            return text, None
        return text + ' Shall I go and look?', (
            f'You said this unprompted a moment ago: "{text} Shall I go and look?". '
            'If they say yes, run the check_door skill; if no, leave it.')

    def heard(self, minutes=30):
        """For the ``heard`` tool: recent sounds, newest first."""
        now = time.time()
        out = [{'sound': lab.replace('_', ' '), 'ago_min': round((now - t) / 60, 1),
                'where': w or 'unknown direction', 'score': round(s, 2)}
               for t, lab, w, s in reversed(self.events) if now - t <= minutes * 60]
        return {'heard': out} if out else {'heard': [], 'note': f'nothing in {minutes} min'}

    # --- bodies -------------------------------------------------------------------

    def on_bodies(self, bodies):
        """``bodies``: [{'track', 'name', 'waving', 'lying', 'bearing'}] in view now."""
        now = self.clock()
        live = set()
        for b in bodies:
            tr = b['track']
            live.add(tr)
            if b.get('lying'):
                self._lying.setdefault(tr, now)
                if (now - self._lying[tr] >= LYING_CHECK_S and not self._checking
                        and now - self._checked.get(tr, -math.inf) > LYING_RECHECK_S):
                    self._checked[tr] = now
                    self._checking = True
                    threading.Thread(target=self._check_on, args=(b,), daemon=True).start()
            else:
                self._lying.pop(tr, None)
            if b.get('waving') and now - self._waves.get(tr, -math.inf) > WAVE_COOLDOWN_S \
                    and now - self._last_wave > WAVE_ANY_COOLDOWN_S and self.idle():
                self._waves[tr] = self._last_wave = now
                self._wave(b)
        for tr in list(self._lying):
            if tr not in live:
                self._lying.pop(tr, None)

    def _wave(self, b):
        name = b.get('name') or ''
        self.log(f'wave from {name or "someone"} (track {b["track"]})')
        if self.ack is not None:
            self.ack()                       # seen: the eyes blink before he moves or speaks
        if self.wave_action == 'come':
            res = self.come({'name': name, 'bearing': b.get('bearing'), 'track': b['track']})
            if res and res.get('ok'):
                return
        if b.get('bearing') is not None:
            self.look(b['bearing'])
        if self.gesture is not None:
            self.gesture('wave')             # wave back (refused if the arms are busy)
        self.announce(f'Yes, {name}?' if name else 'Yes?', listen=True)

    def _check_on(self, b):
        try:
            name = b.get('name') or ''
            who = f'{name}, ' if name else ''
            for attempt in range(2):
                q = f'{who}are you OK?' if attempt == 0 else \
                    f'{who}are you OK? Say yes if you are.'
                answer = self.ask(q, ANSWER_S)
                if answer is None:            # couldn't ask (busy): try again later
                    self._checked.pop(b['track'], None)
                    return
                verdict = classify_answer(answer)
                self.log(f'check on {name or "someone"}: {answer!r} -> {verdict}')
                if verdict == 'fine':
                    self.announce('OK, good.')
                    return
                if verdict == 'help':
                    break
            text = (f'{name or "Someone"} may have fallen and needs help!')
            for _ in range(3):
                self.announce(text, urgent=True)
            self.notify(text)
        finally:
            self._checking = False

    # --- tick ---------------------------------------------------------------------

    def tick(self):
        """Say queued when-free announcements (from the agent's tick)."""
        with self._lock:
            now = self.clock()
            self.pending = [p for p in self.pending if now - p[0] < WHEN_FREE_STALE_S]
            if not self.pending or not self.idle():
                return
            _, text, note = self.pending.pop(0)
        self.announce(text, listen=True, **({'note': note} if note else {}))
