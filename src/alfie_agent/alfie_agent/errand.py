"""
errand — go somewhere, find someone, say something, come back and report.

"Go to the family room and tell Dani that dinner is ready" and "go see if
Gracie is in the kitchen" are errands: skills of kind ``errand``
(skills/*.yaml) whose steps this module runs on Body's task thread.

Steps (``say`` templates take {who}, {place}, {message}):

    go: "{place}"     drive to a named place (its most central spot). An empty
                      place means "where {who} was last seen".
    find: "{who}"     look for a known person (face) or pet: sweep the head all
                      the way around, walk up to anyone/any dog not yet
                      recognized, try the place's other spots. Sets found.
    say: "..."        speak, facing them; skipped when the find failed.
    return: start     drive back to where the errand started ('previous': to
                      where the last errand started, for "come back").
    mark: "{place}"   remember the robot's current spot as a place.

The plan's ``say`` has the final report: ``done`` (found, or no find step),
``missing`` (the find failed).

The runner only talks to the robot through three small interfaces, so it runs
the same against the real robot (navigation.py, Body) and against the fakes in
test/test_errand.py:

    nav   ready() -> None | why not; pose() -> (x, y, yaw) | None;
          go(x, y, yaw, cancelled, timeout_s) -> 'arrived' | 'cancelled' | why not
          (``cancelled()`` -> bool is polled);
          places: alfie_nav.places.PlaceStore
    eyes  known(name) -> (canonical name, 'person' | 'pet') | None;
          start() / stop(); detections(since) -> [Sighting];
          locate(sighting) -> (x, y) | None
    act   look(yaw, pitch, timeout_s) -> True | False | None (cancelled);
          head() -> [yaw, pitch, roll] | None; say(text) -> bool (False: cancelled);
          cancelled() -> bool; stage(text); log(text)
"""
from dataclasses import dataclass, field
import difflib
import math
import time

from alfie_agent import head_motion as hm
from alfie_nav.places import normalize

STEP_KINDS = ('go', 'find', 'say', 'return', 'mark')

# Head pitch while searching (servo, + = down): faces of people standing or
# sitting are level or above the 1 m camera; dogs are on the floor.
SEARCH_PITCH = {'person': -0.1, 'pet': 0.25, None: 0.05}
LOOK_PITCH = {'person': -0.15, 'pet': 0.3, None: 0.0}
# Seconds to watch at each sweep stop: face_node runs at 4 Hz and names a track
# after 2 votes; pet_node detects about once a second.
DWELL_S = {'person': 2.0, 'pet': 3.5, None: 3.5}
RECOGNIZE_S = {'person': 4.0, 'pet': 6.0, None: 6.0}
STANDOFF_M = 1.1          # stop this far from someone we walk up to
NEAR_ENOUGH_M = 1.8       # closer than this: don't drive, just look
SAME_M = 0.8              # candidates closer than this are the same one
MAX_SPOTS = 3             # spots of a place to search from
MAX_CANDIDATES = 4        # unrecognized people/dogs to walk up to per spot
GO_TIMEOUT_S = 150.0
HEAD_TIMEOUT_S = 5.0
LOCALIZE_DWELL_S = 1.5    # per head stop while waiting for RTAB-Map to recognize the place


@dataclass
class Sighting:
    name: str                 # '' = not recognized (yet)
    kind: str                 # 'person' | 'pet'
    box: tuple                # (x0, y0, x1, y1) normalized in the wide eye
    stamp: float              # image time (ROS seconds)
    head_yaw: float = 0.0     # servo yaw when it was seen
    extra: dict = field(default_factory=dict)


def match_name(name, known):
    """The entry of ``known`` ({name: value}) a spoken name means: exact
    after normalizing, else the closest spelling ('Dani' -> 'Danny'); None."""
    key = normalize(name)
    table = {normalize(n): v for n, v in known.items()}
    if key in table:
        return table[key]
    close = difflib.get_close_matches(key, list(table), n=1, cutoff=0.6)
    return table[close[0]] if close else None


class ErrandError(ValueError):
    """The errand can't start; the message says why (and what would help)."""


def fill(template, ctx):
    """str.format with blanks for missing keys and capitalized names."""
    class _D(dict):
        def __missing__(self, key):
            return ''
    vals = _D({k: v for k, v in ctx.items() if isinstance(v, str)})
    return ' '.join(str(template or '').format_map(vals).split())


def prepare(plan, nav, eyes):
    """Check an errand plan can run and resolve its names.

    Returns the context the runner starts from; raises ErrandError with a
    sentence for the LLM (what is missing and how to fix it)."""
    args = dict(plan.get('args') or {})
    ctx = {k: str(v) for k, v in args.items() if isinstance(v, (str, int, float))}
    kinds = [next(iter(s)) for s in plan['steps']]
    moving = any(k in ('go', 'find', 'return') for k in kinds)
    if moving or 'mark' in kinds:
        why = nav.ready()
        if why:
            raise ErrandError(why)

    if 'find' in kinds:
        step = plan['steps'][kinds.index('find')]
        who = fill(step['find'], ctx)
        known = eyes.known(who)
        if known is None:
            raise ErrandError(
                f"I don't know what {who} looks like yet. Introduce us first "
                f"(for a person: 'this is {who}' while they face me; for a dog: "
                f"'this is my dog {who}').")
        ctx['who'], ctx['kind'] = known
        ctx['who_said'] = who

    if 'go' in kinds:
        step = plan['steps'][kinds.index('go')]
        place = fill(step['go'], ctx)
        if place:
            key = nav.places.resolve(place)
            if key is None:
                names = nav.places.names()
                raise ErrandError(
                    f"I don't know where the {normalize(place)} is on my map. "
                    + (f"Places I know: {', '.join(names)}. " if names else
                       "I haven't learned any places yet. ")
                    + "Take me there and say 'this is the "
                    + f"{normalize(place)}'.")
            ctx['place'] = key
            ctx['spots'] = nav.places.poses(key)
        elif ctx.get('who'):
            seen = nav.places.last_seen(ctx['who'])
            if seen is None:
                raise ErrandError(f"I don't know where {ctx['who']} is. "
                                  "Ask which room to look in.")
            if seen.get('place'):
                ctx['place'] = seen['place']
                ctx['spots'] = nav.places.poses(seen['place'])
            else:
                ctx['place'] = 'spot where I last saw them'
                ctx['spots'] = [(seen['x'], seen['y'], 0.0)]
            ctx['last_seen_ago_min'] = round((time.time() - seen.get('t', 0)) / 60)
        else:
            raise ErrandError('Say where to go.')
    if 'mark' in kinds:
        step = plan['steps'][kinds.index('mark')]
        if not normalize(fill(step['mark'], ctx)):
            raise ErrandError('Say what to call this place.')
    return ctx


class ErrandRunner:
    def __init__(self, nav, eyes, act):
        self.nav, self.eyes, self.act = nav, eyes, act
        self.origin = None        # where the errand started, once known

    # --- the plan -------------------------------------------------------------------

    def run(self, plan, ctx):
        """Run the steps; returns the final sentence, or None if cancelled."""
        say = plan.get('say') or {}
        ctx = dict(ctx)
        kinds = [next(iter(s)) for s in plan['steps']]
        if any(k in ('go', 'find', 'return', 'mark') for k in kinds):
            where = self._localize()
            if where is None:
                return None
            if where != 'ok':
                return fill(say.get('failed') or "I couldn't finish: {why}.",
                            {**ctx, 'why': where})
        ctx['origin'] = self.origin = self.nav.pose()
        found = None
        for step in plan['steps']:
            if self.act.cancelled():
                return None
            kind, value = next(iter(step.items()))
            if kind == 'go':
                res = self._go_place(ctx)
            elif kind == 'find':
                res = self._find(ctx)
                if res in (True, False):
                    found, res = res, 'ok'
            elif kind == 'say':
                if found is False:
                    continue
                res = 'ok' if self.act.say(fill(value, ctx)) else None
            elif kind == 'return':
                res = self._return(value == 'previous', ctx)
            elif kind == 'mark':
                res = self._mark(fill(value, ctx), ctx)
            else:
                res = f'I have no step called {kind}'
            if res is None:
                return None
            if res != 'ok':
                return fill(say.get('failed') or "I couldn't finish: {why}.",
                            {**ctx, 'why': res})
        if found is False:
            return fill(say.get('missing') or "I couldn't find {who}.", ctx)
        return fill(say.get('done') or 'Done.', ctx)

    # --- steps --------------------------------------------------------------------

    def _drive(self, x, y, yaw, what):
        self.act.stage(f'driving to {what}')
        res = self.nav.go(x, y, yaw, self.act.cancelled, GO_TIMEOUT_S)
        if res == 'arrived':
            return 'ok'
        if res == 'cancelled':
            return None
        return f"I couldn't get to {what} ({res})"

    def _go_place(self, ctx):
        spots = ctx.get('spots') or []
        if not spots:
            return f"I don't know where the {ctx.get('place')} is"
        why = None
        for x, y, yaw in spots[:MAX_SPOTS]:     # the central spot, else another
            why = self._drive(x, y, yaw, f"the {ctx['place']}")
            if why in ('ok', None):
                ctx['at_spot'] = (x, y, yaw)
                return why
            self.act.log(f'{why}; trying another spot')
        return why

    def _localize(self):
        """Make sure RTAB-Map knows where Alfie is on the map: if it hasn't
        matched him to it yet, look all the way around until it does."""
        if self.nav.localized():
            return 'ok'
        self.act.stage('working out where I am')
        for yaw in hm.room_sweep_yaws():
            if self.act.look(yaw, 0.0, HEAD_TIMEOUT_S) is None:
                return None
            end = time.monotonic() + LOCALIZE_DWELL_S
            while time.monotonic() < end:
                if self.act.cancelled():
                    return None
                if self.nav.localized():
                    self.act.look(0.0, 0.0, HEAD_TIMEOUT_S)
                    return 'ok'
                time.sleep(0.1)
        self.act.look(0.0, 0.0, HEAD_TIMEOUT_S)
        return "I couldn't work out where I am on my map"

    def _return(self, previous, ctx):
        origin = ctx.get('previous_origin' if previous else 'origin')
        if origin is None:
            return "I don't remember where I came from" if previous else 'ok'
        return self._drive(*origin, 'where you sent me from' if previous else 'where I started')

    def _mark(self, name, ctx):
        pose = self.nav.pose()
        if pose is None:
            return "I don't know where I am on the map"
        ctx['place'] = self.nav.places.add(name, *pose, src='told')
        return 'ok'

    # --- finding --------------------------------------------------------------------

    def _find(self, ctx):
        """True found (and facing them), False not found, None cancelled."""
        who, kind = ctx['who'], ctx.get('kind')
        self.eyes.start()
        try:
            here = ctx.get('at_spot') or self.nav.pose()
            spots = [here] + [s for s in (ctx.get('spots') or [])
                              if here is None or math.hypot(s[0] - here[0], s[1] - here[1]) > 1.0]
            checked = []
            for i, spot in enumerate(spots[:MAX_SPOTS]):
                if i > 0:
                    res = self._drive(*spot, f"another spot in the {ctx.get('place')}")
                    if res is None:
                        return None
                    if res != 'ok':
                        continue
                self.act.stage(f'looking for {who}')
                hit, candidates = self._sweep(who, kind)
                if hit is None:
                    return None
                if hit:
                    return self._meet(who, kind, hit)
                robot = self.nav.pose()
                candidates = [c for c in candidates
                              if all(math.hypot(c[0] - o[0], c[1] - o[1]) > SAME_M
                                     for o in checked)]
                if robot is not None:
                    candidates.sort(key=lambda c: math.hypot(c[0] - robot[0], c[1] - robot[1]))
                for c in candidates[:MAX_CANDIDATES]:
                    checked.append(c)
                    self.act.stage(f'checking whether that is {who}')
                    got = self._check(who, kind, c)
                    if got is None:
                        return None
                    if got:
                        return True
            return False
        finally:
            self.eyes.stop()

    def _matches(self, s, who, kind):
        return s.name and normalize(s.name) == normalize(who) and \
            (kind is None or s.kind == kind)

    def _sweep(self, who, kind):
        """Turn the head all the way round, watching at each stop.

        Returns (sighting of who | None-if-cancelled | False, [(x, y)] of
        unrecognized people/dogs of the right kind)."""
        pitch = SEARCH_PITCH.get(kind, SEARCH_PITCH[None])
        candidates = []
        for yaw in hm.room_sweep_yaws():
            reached = self.act.look(yaw, pitch, HEAD_TIMEOUT_S)
            if reached is None:
                return None, []
            hit, unknown = self._watch(who, kind, DWELL_S.get(kind, DWELL_S[None]))
            if hit is None:
                return None, []
            if hit:
                return hit, []
            for s in unknown:
                xy = self.eyes.locate(s)
                if xy is not None and all(math.hypot(xy[0] - c[0], xy[1] - c[1]) > SAME_M
                                          for c in candidates):
                    candidates.append(xy)
        self.act.look(0.0, pitch, HEAD_TIMEOUT_S)
        return False, candidates

    def _watch(self, who, kind, seconds):
        """Watch for ``seconds``: (sighting of who | False | None if cancelled,
        unrecognized sightings of the right kind, latest per track)."""
        since = self._now()
        end = time.monotonic() + seconds
        unknown = {}
        while time.monotonic() < end:
            if self.act.cancelled():
                return None, []
            for s in self.eyes.detections(since):
                if self._matches(s, who, kind):
                    return s, []
                if not s.name and (kind is None or s.kind == kind):
                    unknown[(s.kind, s.extra.get('track'))] = s
            time.sleep(0.1)
        return False, list(unknown.values())

    def _now(self):
        return getattr(self.eyes, 'now', time.time)()

    def _approach(self, xy, what):
        """Walk up to STANDOFF_M from xy, facing it. 'ok', None (cancelled) or
        'ok' anyway when the way is blocked (we look from where we are)."""
        robot = self.nav.pose()
        if robot is None:
            return 'ok'
        dx, dy = xy[0] - robot[0], xy[1] - robot[1]
        d = math.hypot(dx, dy)
        if d <= NEAR_ENOUGH_M:
            return 'ok'
        yaw = math.atan2(dy, dx)
        for standoff in (STANDOFF_M, STANDOFF_M + 0.5):
            gx, gy = xy[0] - dx / d * standoff, xy[1] - dy / d * standoff
            res = self._drive(gx, gy, yaw, what)
            if res is None:
                return None
            if res == 'ok':
                return 'ok'
        return 'ok'

    def _look_at(self, xy, kind, timeout=HEAD_TIMEOUT_S):
        robot = self.nav.pose()
        if robot is None:
            return True
        bearing = math.remainder(math.atan2(xy[1] - robot[1], xy[0] - robot[0]) - robot[2],
                                 2 * math.pi)
        return self.act.look(hm.YAW_SIGN * bearing, LOOK_PITCH.get(kind, 0.0), timeout)

    def _check(self, who, kind, xy):
        """Walk up to an unrecognized person/dog and see who it is."""
        if self._approach(xy, 'them') is None:
            return None
        if self._look_at(xy, kind) is None:
            return None
        hit, _ = self._watch(who, kind, RECOGNIZE_S.get(kind, RECOGNIZE_S[None]))
        if hit is None:
            return None
        if hit:
            return self._center(hit, kind)
        return False

    def _meet(self, who, kind, hit):
        """Recognized ``who`` (perhaps far off): walk up and face them."""
        xy = self.eyes.locate(hit)
        if xy is not None:
            if self._approach(xy, who) is None:
                return None
            if self._look_at(xy, kind) is None:
                return None
            again, _ = self._watch(who, kind, RECOGNIZE_S.get(kind, RECOGNIZE_S[None]))
            if again is None:
                return None
            if again:
                hit = again
        return self._center(hit, kind)

    def _center(self, hit, kind):
        """Turn the head onto a sighting (box offset from the head yaw it was
        seen at); True unless cancelled."""
        cx, cy = (hit.box[0] + hit.box[2]) / 2.0, (hit.box[1] + hit.box[3]) / 2.0
        bearing, _ = hm.image_offset_to_angles(cx, cy, 104.0)
        yaw = hm.bearing_to_yaw(bearing, hit.head_yaw, relative=True)
        return self.act.look(yaw, LOOK_PITCH.get(kind, 0.0), HEAD_TIMEOUT_S) is not None
