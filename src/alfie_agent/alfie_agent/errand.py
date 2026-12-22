"""
errand — go somewhere, find someone, say something, come back and report.

"Go to the family room and tell Dani that dinner is ready" and "go see if
Gracie is in the kitchen" are errands: skills of kind ``errand``
(skills/*.yaml) whose steps this module runs on Body's task thread.

Steps (``say`` templates take {who}, {place}, {message}):

    go: "{place}"     drive to a named place (a room: its set spot, else a step
                      inside; stuck but inside it is there too). An empty
                      place means "where {who} was last seen".
    find: "{who}"     look for a known person (face) or pet: sweep the head all
                      the way around, walk up to anyone/any dog not yet
                      recognized, try the place's other spots. Sets found.
    say: "..."        speak, facing them; skipped when the find failed, as are
                      ask and hand_over.
    return: start     drive back to where the errand started ('previous': to
                      where the last errand started, for "come back").
    mark: "{place}"   remember the robot's current spot as a place.
    block: "{name}"   a no-go zone just ahead (1.2 m wide, 0.3-0.9 m out):
                      "don't go past here", said in a doorway.
    unblock: "{name}" remove no-go zones by name ('all': every one).
    come: true        walk up to whoever asked (the voice's name and
                      direction, then the face in view nearest the middle).
    follow: true      keep 1.2 m behind whoever asked until told to stop or
                      they are out of sight for 8 s.
    ask: "..."        say a question to whoever was found and wait for the
                      answer (sets {answer}); skipped when the find failed.
    tour: "..."       visit every place on the map, nearest first, saying the
                      text at each ("tell everyone dinner is ready").
    task: <task id>   run a trained GR00T task (pick_up_soda_can) where Alfie is.
    hold: true        keep the arms and back as they are (an item in hand)
                      while the policy stands down, until the errand ends.
    hand_over: "..."  say it, wait for the person to answer (they have taken
                      the item), then open the gripper. No answer: keep it.
    release: true     open the gripper ("let go").
    watch: "{who}"    tell the user when {who} is next seen (in {place}, if
                      given); returns at once, the watch lasts 4 hours.
    go: pointed       drive to where someone just pointed (body_node).
    seek: "{what}"    find a thing: where objects_node last saw it (checked
                      with the detector; a spot where it isn't is forgotten),
                      else every place, head tilted down at table height.
                      Sets {found_place}; ``missing`` when it isn't found.
    patrol: true      visit every place, look all round, and report who and
                      what is where ({report}).
    nudge: "{direction}"  a small move, {distance} metres, with no map: back,
                      forward, closer (toward whoever asked), left, right,
                      turn_left, turn_right, turn_around. He looks that way
                      first, and can't drive sideways: left / right are a
                      quarter turn, a short drive and the turn back.
    take: "..."       hold the right hand out open, say it, wait for an answer,
                      then close on what was put there and hold it. {nothing}
                      when nobody answers, they say no, or the hand is empty.
    home: back        the startup sequence again (Body.home_back): head to
                      zero, each arm folded into its tuck, then the back down
                      onto its limit switch and up again. About a minute.
    spot: "a, b"      who is in view, and which of these things ({report}).
    glance: "..."     one picture of what is straight ahead, and the model that
                      sees answers the question from it ({report}).
    see: "..."        the same from three pictures: ahead, 50 deg left, 50 deg
                      right. No picture or no answer fails the step, unless an
                      earlier step already left a {report}: then that one stays.
    notify: "..."     push it to the user's phone, when that is set up.

With no place, ``find`` searches where {who} was last seen, then every other
place, nearest first. The plan's ``say`` has the final report: ``done``
(found, or no find step), ``missing`` (the find failed), ``failed`` ({why}),
``no_answer`` (an ask got none), ``lost`` (follow lost them), ``kept``
(hand_over got no answer, or a "no, wait"), ``nothing`` (take got nothing).

A drive that someone else stops (Stop in the Map Editor, alfie_nav's guard when
he is lifted or e-stopped) ends the errand there with its ``failed`` sentence:
no step sends another goal after it (``_Stopped``).

What ``see`` / ``glance`` report is the model's words about a picture: it is
said or sent (say, notify, the final sentences) and never names a place, a
person or a thing for another step (``WORDS_ONLY``).

The runner only talks to the robot through three small interfaces, so it runs
the same against the real robot (navigation.py, Body) and against the fakes in
test/test_errand.py:

    nav   ready() -> None | why not; pose() -> (x, y, yaw) | None;
          go(x, y, yaw, cancelled) -> 'arrived' | 'cancelled' | why not
          (``cancelled()`` -> bool is polled);
          can_nudge() -> None | why not; nudge('back' | 'forward' | 'turn',
          metres or rad CCW+, cancelled) -> (as go, how far he got);
          places: alfie_nav.places.PlaceStore; zones: alfie_nav.keepout.ZoneStore
    eyes  known(name) -> (canonical name, 'person' | 'pet') | None;
          start() / stop(); detections(since) -> [Sighting];
          locate(sighting) -> (x, y) | None
          go_nowait(x, y, yaw) / stop(): steer without blocking (follow);
          follow_state() -> 'arrived' | 'failed' | 'stopped' (by someone else)
          | None (going, or stopped by us);
          yield_head(): keep nav_head off the head for the next second
    act   look(yaw, pitch, timeout_s) -> True | False | None (cancelled);
          head() -> [yaw, pitch, roll] | None; say(text) -> bool (False: cancelled);
          listen(seconds) -> text | '' (nothing) | None (cancelled);
          run_task(task_id) -> 'ok' | why | None; hold() -> 'ok' | why;
          detect(prompt) -> {'stamp', 'detections': [{label, score, x0..y1}]} | {'error'};
          release() -> 'ok' | why; watch(who, kind, place) -> 'ok' | why;
          reach() -> 'ok' | why | None (hand out, open); grab() -> 'ok' |
          'empty' | why | None; put_away(); notify(text);
          picture() -> JPEG bytes | None; vision(question, [jpeg]) -> the
          answer | None (cancelled, not there, busy);
          cancelled() -> bool; stage(text); log(text)
"""
from dataclasses import dataclass, field
import difflib
import math
import re
import time

from alfie_agent import head_motion as hm
from alfie_nav import keepout
from alfie_nav.objects import canonical
from alfie_nav.places import normalize

STEP_KINDS = ('go', 'find', 'say', 'return', 'mark', 'block', 'unblock', 'come',
              'follow', 'ask', 'tour', 'task', 'hold', 'hand_over', 'release', 'watch',
              'seek', 'patrol', 'nudge', 'take', 'spot', 'notify', 'see', 'glance',
              'home')
# Steps that drive, and so need navigation and a localized robot.
MOVING = ('go', 'find', 'return', 'come', 'follow', 'tour', 'seek', 'patrol')
MAPPED = MOVING + ('mark', 'block')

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
MAX_SPOTS = 3             # spots of a place to go to, or to search from
HOUSE_SPOTS = 2           # ... in each room when looking all over the house
MAX_CANDIDATES = 4        # unrecognized people/dogs to walk up to per spot
STOPPED = 'navigation was cancelled'     # by someone else: Stop in the Map Editor, the e-stop
HEAD_TIMEOUT_S = 5.0
LOCALIZE_DWELL_S = 1.5    # per head stop while waiting for RTAB-Map to recognize the place
LOCALIZE_MAX_S = 120.0    # the localizer looks round up to three times
# "Come here": stop this far from them. Where they are is the middle of a
# person, whose chair reaches ~0.4 m further: at 0.9 he ended up against it.
COME_M = 1.2
COME_STANDOFFS_M = (COME_M, COME_M + 0.5, COME_M + 1.0)  # when nearer is blocked
FOLLOW_GAP_M = 1.2        # follow this far behind
FOLLOW_LOST_S = 8.0
FOLLOW_BACKOFF_M = 0.3     # a follow goal that fails is retried this much further back
FOLLOW_RESET_M = 0.6       # ... until the person has moved this far from where it failed
FOLLOW_MAX_S = 600.0
LISTEN_S = 12.0           # wait this long for an answer
POINTED_STANDOFF_M = 0.6  # stop this short of where someone pointed
SEEK_STANDOFF_M = 0.9     # stand this far from a thing to look at it
SEEK_PITCHES = (0.45, 0.15)   # head pitch (down +) for the floor-to-table band, then tables
SEEK_TRIES = 3            # detector calls per look
SEEK_SCORE = 0.15
CAMERA_HEIGHT_M = 1.0     # eyes above the floor (back up), for looking at a height
PATROL_DWELL_S = 1.5
PATROL_ROOM_M = 4.0       # who counts as in the room being checked
HAND_OVER_S = 20.0
# Small moves: the most he does in one go (m), and what he does when not told.
MOVE_MAX_M = {'back': 0.5, 'forward': 1.0, 'closer': 1.0, 'left': 0.6, 'right': 0.6}
MOVE_M = 0.3
TURNS = {'turn_left': math.pi / 2, 'turn_right': -math.pi / 2, 'turn_around': math.pi}
MOVE_WORDS = {'backward': 'back', 'backwards': 'back', 'backup': 'back', 'back_up': 'back',
              'away': 'back', 'forwards': 'forward', 'ahead': 'forward', 'straight': 'forward',
              'near': 'closer', 'nearer': 'closer', 'toward_me': 'closer',
              'around': 'turn_around', 'turn': 'turn_around', 'rotate': 'turn_around'}
# The guard wants a couple of steady depth frames of the floor that way, from a
# head pitched down at least 0.2 (alfie_nav guard). Short of straight back,
# which is the neck's limit.
MOVE_PITCH, BEHIND_YAW, MOVE_LOOK_S = 0.35, 2.95, 2.0
FACE_FIRST_RAD = 0.25     # 'closer': turn to them first when further off than this
SPOT_DWELL_S, SPOT_SCORE = 2.0, 0.2
SPOT_PITCHES = (-0.1, 0.35)   # faces, then the floor
NO = re.compile(r"\b(no|nope|never ?mind|forget it|cancel|not now|nothing)\b")
# hand_over: an answer that is not "I have it". He keeps hold (the item would
# drop), so when in doubt it is one of these.
KEEP = re.compile(r"\b(no(?! (problem|worries))|nope|not (yet|now|ready)|wait|hold on|hang on|"
                  r"one (second|sec|moment|minute)|don.?t(?! worry)|do not|"
                  r"keep (it|hold|holding)|stop|never ?mind|forget it|cancel)\b")
# see / glance: servo yaw of each picture (ahead, 50 deg left, 50 deg right),
# head level, and how long the camera gets to catch up with the head.
SEE_VIEWS = (('straight ahead', 0.0), ('to your left', hm.YAW_SIGN * math.radians(50.0)),
             ('to your right', -hm.YAW_SIGN * math.radians(50.0)))
SEE_PITCH, SEE_SETTLE_S = 0.0, 0.5
REPORT_MAX = 300          # characters of what he saw that are said
# Context the vision model wrote: words to say or send, never a step's target.
WORDS_ONLY = ('report',)
TOUR_SKIP_M = 2.5         # places this close to one already visited are skipped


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


def parse_move(direction, distance=None):
    """('back', 0.3) from spoken words; a turn has 0 metres. ErrandError if
    the direction means nothing."""
    key = normalize(direction).replace(' ', '_').replace('-', '_')
    key = MOVE_WORDS.get(key, key)
    if key in TURNS:
        return key, 0.0
    if key not in MOVE_MAX_M:
        raise ErrandError('direction must be one of ' + ', '.join([*MOVE_MAX_M, *TURNS]) + '.')
    try:
        metres = abs(float(distance)) or MOVE_M
    except (TypeError, ValueError):
        metres = MOVE_M
    return key, min(metres, MOVE_MAX_M[key])


def listed(parts):
    """'a', 'a and b', 'a, b and c'."""
    return parts[0] if len(parts) == 1 else ', '.join(parts[:-1]) + ' and ' + parts[-1]


def one_line(text, limit=REPORT_MAX):
    """What the vision model answered, as one line to say: at most ``limit``
    characters, cut at the end of a sentence when there is one."""
    text = ' '.join(str(text or '').split())
    if len(text) <= limit:
        return text
    cut = text[:limit]
    end = max(cut.rfind(mark) for mark in ('. ', '! ', '? '))
    if end >= limit // 3:
        return cut[:end + 1]
    return cut[:cut.rfind(' ')].rstrip(' ,;:') + '...'


class _Stopped(Exception):
    """Someone else stopped navigation (Stop in the Map Editor, alfie_nav's
    guard when he is lifted or e-stopped): the errand ends where he stands."""


def prepare(plan, nav, eyes):
    """Check an errand plan can run and resolve its names.

    Returns the context the runner starts from; raises ErrandError with a
    sentence for the LLM (what is missing and how to fix it)."""
    args = dict(plan.get('args') or {})
    ctx = {k: str(v) for k, v in args.items() if isinstance(v, (str, int, float))}
    kinds = [next(iter(s)) for s in plan['steps']]
    ctx['looking'] = 'find' in kinds      # for someone: how to go into a room
    if any(k in MAPPED for k in kinds):
        why = nav.ready()
        if why:
            raise ErrandError(why)
    if 'nudge' in kinds:
        why = nav.can_nudge()
        if why:
            raise ErrandError(why)
        step = plan['steps'][kinds.index('nudge')]
        ctx['move'] = parse_move(fill(step['nudge'], ctx), ctx.get('distance'))

    for kind in ('find', 'watch'):
        if kind not in kinds:
            continue
        step = plan['steps'][kinds.index(kind)]
        who = fill(step[kind], ctx)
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
        if place == 'pointed':
            got = eyes.pointed() if hasattr(eyes, 'pointed') else None
            if got is None:
                raise ErrandError("I didn't see where you pointed. Stand where I can see "
                                  "you, point at the spot with your arm straight, and ask again.")
            ctx['pointed'] = (got[0], got[1])
            ctx['place'] = 'spot you pointed at'
        elif place:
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
            _search_house(ctx, nav)
        else:
            raise ErrandError('Say where to go.')
    if 'watch' in kinds and ctx.get('place'):
        key = nav.places.resolve(ctx['place'])
        if key is None:
            raise ErrandError(f"I don't know where the {normalize(ctx['place'])} is on my map.")
        ctx['place'] = key
    if 'seek' in kinds:
        step = plan['steps'][kinds.index('seek')]
        what = canonical(fill(step['seek'], ctx))
        if not what:
            raise ErrandError('Say what to look for.')
        objects = getattr(nav, 'objects', None)
        spots = objects.where(what) if objects is not None else []
        ctx['what'] = what
        # The room by today's outlines; the stored name is from when it was seen.
        ctx['object_spots'] = [(s['x'], s['y'], s.get('z', 0.5),
                                nav.places.nearest(s['x'], s['y'])[0] or s.get('place'))
                               for s in spots]
        if spots:
            ctx['place'] = ctx['object_spots'][0][3] or 'spot where I last saw it'
            ctx['last_seen_ago_min'] = round((time.time() - spots[0].get('t', 0)) / 60)
        names = nav.places.names()
        if not spots and not names:
            raise ErrandError(f"I haven't seen any {what} and I haven't learned any rooms "
                              "to look in.")
        ctx['search'] = _nearest_first(names, nav)
    if ('tour' in kinds or 'patrol' in kinds) and not nav.places.names():
        raise ErrandError("I haven't learned any places yet. Teach me the rooms "
                          "('this is the kitchen') with navigation running.")
    if 'mark' in kinds:
        step = plan['steps'][kinds.index('mark')]
        if not normalize(fill(step['mark'], ctx)):
            raise ErrandError('Say what to call this place.')
    return ctx


def _nearest_first(names, nav):
    robot = nav.pose()

    def dist(name):
        poses = nav.places.poses(name)
        if not poses or robot is None:
            return math.inf
        return math.hypot(poses[0][0] - robot[0], poses[0][1] - robot[1])
    return sorted(names, key=dist)


def _search_house(ctx, nav):
    """No room given: where {who} was last seen first, then every other place
    nearest first (``search``), and say where we start."""
    names = nav.places.names()
    seen = nav.places.last_seen(ctx['who'])
    if not names and seen is None:
        raise ErrandError(f"I don't know where {ctx['who']} is and I haven't "
                          "learned any places to look in. Ask which room to look in.")
    robot = nav.pose()
    order = []
    if seen is not None:
        ctx['last_seen_ago_min'] = round((time.time() - seen.get('t', 0)) / 60)
        if seen.get('place'):
            order.append(seen['place'])

    def dist(name):
        poses = nav.places.poses(name)
        if not poses or robot is None:
            return math.inf
        return math.hypot(poses[0][0] - robot[0], poses[0][1] - robot[1])
    order += sorted((n for n in names if n not in order), key=dist)
    if order:
        ctx['place'], ctx['spots'] = order[0], nav.places.poses(order[0])
    else:                    # seen, but nowhere near a known place
        ctx['place'] = 'spot where I last saw them'
        ctx['spots'] = [(seen['x'], seen['y'], 0.0)]
    ctx['search'] = order or [ctx['place']]
    ctx['search_all'] = True


def went_ok(plan, outcome):
    """Did the errand do what it was for? Not finding someone is an answer when
    the errand was to look (look_for), and a failure when it was to tell, ask or
    give them something, or to find a thing."""
    if outcome == 'missing':
        kinds = {next(iter(s)) for s in plan['steps']}
        return not kinds & {'say', 'ask', 'hand_over', 'seek'}
    return outcome in ('done', 'lost', 'no_answer')


class ErrandRunner:
    def __init__(self, nav, eyes, act):
        self.nav, self.eyes, self.act = nav, eyes, act
        self.origin = None        # where the errand started, once known
        self.outcome = 'failed'   # or done, missing, no_answer, lost, kept, nothing
        self.saw = False          # its report holds what the vision model wrote

    # --- the plan -------------------------------------------------------------------

    def run(self, plan, ctx):
        """Run the steps; returns the final sentence, or None if cancelled."""
        say = plan.get('say') or {}
        ctx = dict(ctx)
        try:
            return self._run(plan, ctx, say)
        except _Stopped as stop:
            return fill(say.get('failed') or "I couldn't finish: {why}.",
                        {**ctx, 'why': str(stop)})

    def _run(self, plan, ctx, say):
        kinds = [next(iter(s)) for s in plan['steps']]

        def unseen():             # the context without what the model saw
            return {k: v for k, v in ctx.items() if k not in WORDS_ONLY}

        def named(step, template):
            """A step that acts on a name (a place, a zone): the name can't
            come from what was seen."""
            name = fill(template, unseen())
            if name != fill(template, ctx):
                return "what I saw can't be the name of a place or a zone"
            return step(name, ctx)
        if any(k in MAPPED for k in kinds):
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
            elif kind in ('say', 'ask', 'hand_over') and found is False:
                continue
            elif kind == 'say':
                res = 'ok' if self.act.say(fill(value, ctx)) else None
            elif kind == 'ask':
                res = self._ask(fill(value, ctx), ctx)
            elif kind == 'come':
                res = self._come(ctx)
            elif kind == 'follow':
                res = self._follow(ctx)
            elif kind == 'tour':
                res = self._tour(fill(value, ctx), ctx)
            elif kind == 'task':
                self.act.stage(f'doing {value.replace("_", " ")}')
                res = self.act.run_task(value)
            elif kind == 'home':
                self.act.stage('folding my arms and calibrating my back')
                res = self.act.home_back()
            elif kind == 'hold':
                res = self.act.hold()
            elif kind == 'hand_over':
                res = self._hand_over(fill(value, ctx), ctx)
            elif kind == 'release':
                res = self.act.release()
            elif kind == 'watch':
                res = self.act.watch(ctx['who'], ctx.get('kind'), ctx.get('place') or '')
            elif kind == 'seek':
                res = self._seek(ctx)
                if res in (True, False):
                    found, res = res, 'ok'
            elif kind == 'patrol':
                res = self._patrol(ctx)
            elif kind == 'nudge':
                res = self._nudge(ctx)
            elif kind == 'take':
                res = self._take(fill(value, ctx))
            elif kind == 'spot':
                res = self._spot(value, ctx)
            elif kind in ('see', 'glance'):
                # (its question may quote the detector's report, not the model's own)
                res = self._see(fill(value, unseen() if self.saw else ctx), ctx,
                                wide=kind == 'see')
            elif kind == 'notify':
                self.act.notify(fill(value, ctx))
                res = 'ok'
            elif kind == 'return':
                res = self._return(value == 'previous', ctx)
            elif kind == 'mark':
                res = named(self._mark, value)
            elif kind == 'block':
                res = named(self._block, value)
            elif kind == 'unblock':
                res = named(self._unblock, value)
            else:
                res = f'I have no step called {kind}'
            if res is None:
                return None
            if res in ('lost', 'kept', 'nothing'):
                self.outcome = res
                return fill(say.get(res) or 'Done.', ctx)
            if res != 'ok':
                return fill(say.get('failed') or "I couldn't finish: {why}.",
                            {**ctx, 'why': res})
        if found is False:
            self.outcome = 'missing'
            return fill(say.get('missing') or "I couldn't find {who}{what}.",
                        {'who': '', 'what': '', **ctx})
        if 'ask' in kinds and not ctx.get('answer'):
            self.outcome = 'no_answer'
            return fill(say.get('no_answer') or "{who} didn't answer.", ctx)
        self.outcome = 'done'
        return fill(say.get('done') or 'Done.', ctx)

    # --- steps --------------------------------------------------------------------

    def _drive(self, x, y, yaw, what, room=None, near=None):
        """'ok', None (cancelled) or why not. Stuck on the way but inside
        ``room`` is there too: someone who can't get to the far side of the
        kitchen is still in the kitchen. ``near``: whom he is walking up to
        (nav.go)."""
        self.act.stage(f'driving to {what}')
        res = self.nav.go(x, y, yaw, self.act.cancelled, near=near)
        if res == 'arrived':
            return 'ok'
        if res == 'cancelled':
            return None
        self._not_stopped(res, f'on the way to {what}')
        if room and self._inside(room):
            self.act.log(f'{what}: {res}; in the {room} all the same, so staying here')
            return 'ok'
        return f"I couldn't get to {what} ({res})"

    @staticmethod
    def _not_stopped(res, where):
        """Every result of a drive passes here (_drive, a small move, the
        follow goal): one that someone else stopped ends the errand, whatever
        step it is in, so none can go on to its next goal."""
        if res == STOPPED:
            raise _Stopped(f'navigation was stopped {where}')

    def _inside(self, room):
        """Is he in the room drawn as ``room``, and sure of it?"""
        pose = self.nav.pose() if self.nav.localized() else None
        in_room = getattr(self.nav.places, 'in_room', None)
        if pose is None or in_room is None or not in_room(room, pose[0], pose[1]):
            return False
        # A pantry drawn inside the kitchen is the pantry.
        return self.nav.places.room_here(pose[0], pose[1]) == self.nav.places.resolve(room)

    def _go_place(self, ctx):
        if ctx.get('pointed') is not None:
            return self._approach(ctx['pointed'], 'where you pointed',
                                  standoff=POINTED_STANDOFF_M,
                                  near_enough=POINTED_STANDOFF_M + 0.3)
        # Where to stop depends on where he comes from, so it is asked now.
        place = ctx.get('place')
        if place and self.nav.places.knows(place):
            ctx['spots'] = self.nav.places.arrive(place, looking=bool(ctx.get('looking')))
        spots = ctx.get('spots') or []
        if not spots:
            return f"I don't know where the {place} is"
        why = None
        for spot in spots[:MAX_SPOTS]:
            if why is not None:
                self.act.log(f'{why}; trying another spot')
            why = self._drive(*spot, f'the {place}', room=place)
            if why in ('ok', None):
                ctx['at_spot'] = self.nav.pose() or spot
                return why
        return why

    def _block(self, name, ctx):
        pose = self.nav.pose()
        if pose is None:
            return "I don't know where I am on the map"
        ctx['zone'] = self.nav.zones.add(name or 'no-go zone', keepout.ahead_rect(*pose))
        return 'ok'

    def _unblock(self, name, ctx):
        gone = self.nav.zones.remove(name or 'all')
        if not gone:
            names = sorted(self.nav.zones.zones())
            return (f"there is no no-go zone called {name}"
                    + (f" (there are: {', '.join(names)})" if names else ''))
        ctx['zones'] = ', '.join(gone)
        return 'ok'

    def _localize(self):
        """Make sure Alfie knows where he is on the map. alfie_nav's localizer
        looks round for it when there is one; without, look all the way around
        until RTAB-Map has matched him to the map."""
        if self.nav.localized():
            return 'ok'
        self.act.stage('working out where I am')
        localize = getattr(self.nav, 'localize', None)
        if localize is not None and localize():
            end = time.monotonic() + LOCALIZE_MAX_S
            while time.monotonic() < end:
                if self.act.cancelled():
                    return None
                if self.nav.localized():
                    return 'ok'
                if not self.nav.localizing():
                    break
                time.sleep(0.1)
            return "I couldn't work out where I am on my map"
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
        room_here = getattr(self.nav.places, 'room_here', None)
        return self._drive(*origin, 'where you sent me from' if previous else 'where I started',
                           room=room_here(origin[0], origin[1]) if room_here else None)

    def _mark(self, name, ctx):
        pose = self.nav.pose()
        if pose is None:
            return "I don't know where I am on the map"
        ctx['place'] = self.nav.places.add(name, *pose, src='told')
        return 'ok'

    # --- small moves --------------------------------------------------------------

    def _nudge(self, ctx):
        direction, metres = ctx['move']
        if direction in TURNS:
            moves = [('turn', TURNS[direction])]
        elif direction in ('left', 'right'):
            side = math.pi / 2 if direction == 'left' else -math.pi / 2
            moves = [('turn', side), ('forward', metres), ('turn', -side)]
        elif direction == 'closer':
            bearing = (ctx.get('caller') or {}).get('bearing')
            moves = [('forward', metres)]
            if bearing is not None and abs(bearing) > FACE_FIRST_RAD:
                moves.insert(0, ('turn', math.remainder(bearing, 2 * math.pi)))
        else:
            moves = [(direction, metres)]
        for kind, amount in moves:
            if kind != 'turn':
                seen = self._look_where(kind)
                if seen != 'ok':
                    return seen
            self.act.stage('turning' if kind == 'turn' else f'moving {kind}')
            why, moved = self.nav.nudge(kind, amount, self.act.cancelled)
            if why == 'cancelled':
                return None
            self._not_stopped(why, 'while I was turning' if kind == 'turn'
                              else f'while I was moving {kind}')
            if why != 'arrived':
                if kind != 'turn' and moved >= 0.05:
                    return f'I only got {round(moved * 100)} centimetres, {why}'
                return why
        return 'ok'

    def _look_where(self, kind):
        """Look at the floor he is about to drive over. 'ok', None or why."""
        self.act.stage('looking where I am going')
        yaw = 0.0
        if kind == 'back':          # the way round the head is already turned
            yaw = math.copysign(BEHIND_YAW, (self.act.head() or [1.0])[0])
        got = self.act.look(yaw, MOVE_PITCH, HEAD_TIMEOUT_S)
        if got is None:
            return None
        if not got:
            return "I couldn't turn my head to look where I was going"
        return 'ok' if self._dwell(MOVE_LOOK_S) else None

    def _dwell(self, seconds):
        """Wait; False if cancelled."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.act.cancelled():
                return False
            time.sleep(0.05)
        return True

    # --- finding --------------------------------------------------------------------

    def _find(self, ctx):
        """True found (and facing them), False not found, None cancelled.
        Searches ``ctx['search']`` (places, the first one where we are) when
        given, else the current place."""
        places = ctx.get('search') or [ctx.get('place')]
        self.eyes.start()
        try:
            for i, place in enumerate(places):
                if i > 0:
                    spots = self.nav.places.arrive(place, looking=True)
                    if not spots:
                        continue
                    res = self._drive(*spots[0], f'the {place}', room=place)
                    if res is None:
                        return None
                    if res != 'ok':
                        self.act.log(f'{res}; skipping the {place}')
                        continue
                    ctx.update(place=place, spots=spots, at_spot=self.nav.pose() or spots[0])
                got = self._search_place(ctx, MAX_SPOTS if len(places) == 1 else HOUSE_SPOTS)
                if got:
                    # Where they really are: we may have walked up to them
                    # through a doorway into the next room.
                    pose = self.nav.pose()
                    near = self.nav.places.nearest(pose[0], pose[1])[0] if pose else None
                    ctx['place'] = near or ctx.get('place')
                if got is not False:
                    return got
            if ctx.get('search_all') and len(places) > 1:
                ctx['place'] = 'house'
            return False
        finally:
            self.eyes.stop()

    def _search_place(self, ctx, max_spots):
        """From where he stopped, a step inside the room, then from further in."""
        who, kind = ctx['who'], ctx.get('kind')
        here = ctx.get('at_spot') or self.nav.pose()
        spots = [here] + [s for s in (ctx.get('spots') or [])
                          if here is None or math.hypot(s[0] - here[0], s[1] - here[1]) > 1.0]
        checked, looked = [], None
        for i, spot in enumerate(spots[:max_spots]):
            if i > 0:
                res = self._drive(*spot, f"another spot in the {ctx.get('place')}")
                if res is None:
                    return None
                if res != 'ok':
                    # As far as he got is worth a look too, if he got anywhere.
                    self.act.log(res)
                    pose = self.nav.pose()
                    if pose is None or looked is None or \
                            math.hypot(pose[0] - looked[0], pose[1] - looked[1]) < 1.0:
                        continue
            looked = self.nav.pose()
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

    @staticmethod
    def _kind_ok(s, kind):
        """A body (body_node) is a person."""
        return kind is None or s.kind == kind or (kind == 'person' and s.kind == 'body')

    def _matches(self, s, who, kind):
        return s.name and normalize(s.name) == normalize(who) and self._kind_ok(s, kind)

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
                if not s.name and self._kind_ok(s, kind):
                    unknown[(s.kind, s.extra.get('track'))] = s
            time.sleep(0.1)
        return False, list(unknown.values())

    def _now(self):
        return getattr(self.eyes, 'now', time.time)()

    def _approach(self, xy, what, standoff=STANDOFF_M, near_enough=NEAR_ENOUGH_M,
                  being=False):
        """Walk up to ``standoff`` from xy, facing it. 'ok', None (cancelled) or
        'ok' anyway when the way is blocked (we look from where we are).
        ``being``: a person or a pet, whom he must not end up against."""
        robot = self.nav.pose()
        if robot is None:
            return 'ok'
        dx, dy = xy[0] - robot[0], xy[1] - robot[1]
        d = math.hypot(dx, dy)
        if d <= near_enough:
            return 'ok'
        yaw = math.atan2(dy, dx)
        for standoff in (standoff, standoff + 0.5):
            gx, gy = xy[0] - dx / d * standoff, xy[1] - dy / d * standoff
            res = self._drive(gx, gy, yaw, what, near=xy if being else None)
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
        if self._approach(xy, 'them', being=True) is None:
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
            if self._approach(xy, who, being=True) is None:
                return None
            if self._look_at(xy, kind) is None:
                return None
            again, _ = self._watch(who, kind, RECOGNIZE_S.get(kind, RECOGNIZE_S[None]))
            if again is None:
                return None
            if again:
                hit = again
        return self._center(hit, kind)

    def _center(self, hit, kind, timeout=HEAD_TIMEOUT_S):
        """Turn the head onto a sighting (box offset from the head yaw it was
        seen at); True unless cancelled."""
        cx, cy = (hit.box[0] + hit.box[2]) / 2.0, (hit.box[1] + hit.box[3]) / 2.0
        bearing, _ = hm.image_offset_to_angles(cx, cy, 104.0)
        yaw = hm.bearing_to_yaw(bearing, hit.head_yaw, relative=True)
        return self.act.look(yaw, LOOK_PITCH.get(kind, 0.0), timeout) is not None

    # --- come, follow -------------------------------------------------------------------

    def _caller_sighting(self, ctx, seconds=2.0):
        """The asker in view: the face named as the voice, else the face
        nearest the middle of the view (idle_behavior turns to whoever talks).
        A sighting, False, or None if cancelled."""
        caller = ctx.get('caller') or {}
        name, track = caller.get('name') or '', caller.get('track')
        since = self._now()
        end = time.monotonic() + seconds
        best = None
        while time.monotonic() < end:
            if self.act.cancelled():
                return None
            for s in self.eyes.detections(since):
                if s.kind not in ('person', 'body'):
                    continue
                if track is not None and s.extra.get('track') == ('body', track):
                    return s
                if name and s.name and normalize(s.name) == normalize(name):
                    return s
                if track is not None:
                    continue           # a wave: only that person will do
                # A whole body has a measured position: prefer it to a face.
                off = abs((s.box[0] + s.box[2]) / 2.0 - 0.5) + (0.0 if s.kind == 'body' else 0.05)
                if best is None or off < best[0]:
                    best = (off, s)
            time.sleep(0.1)
        return best[1] if best else False

    def _find_caller(self, ctx):
        """Look where the voice came from, then around: (map xy, sighting) of
        the asker, False if nobody is in view, None if cancelled."""
        caller = ctx.get('caller') or {}
        if caller.get('bearing') is not None:
            if self.act.look(hm.YAW_SIGN * caller['bearing'], LOOK_PITCH['person'],
                             HEAD_TIMEOUT_S) is None:
                return None
        s = self._caller_sighting(ctx)
        if s is None:
            return None
        if s is False:
            self.act.stage('looking for you')
            name = caller.get('name') or ''
            for yaw in hm.room_sweep_yaws():
                if self.act.look(yaw, SEARCH_PITCH['person'], HEAD_TIMEOUT_S) is None:
                    return None
                s = self._caller_sighting(ctx, DWELL_S['person'] if name else 1.0)
                if s is None:
                    return None
                if s:
                    break
            if not s:
                return False
        xy = self.eyes.locate(s)
        return (xy, s) if xy is not None else False

    def _come(self, ctx):
        self.eyes.start()
        try:
            got = self._find_caller(ctx)
            if got is None:
                return None
            if not got:
                return "I can't see you"
            xy, s = got
            robot = self.nav.pose()
            if robot is not None and math.hypot(xy[0] - robot[0], xy[1] - robot[1]) > COME_M + 0.3:
                dx, dy = xy[0] - robot[0], xy[1] - robot[1]
                d = math.hypot(dx, dy)
                # The spot right in front of them is often taken (their chair,
                # a desk, the person themselves on the depth map): try farther
                # back along the way before giving up.
                # (COME_M always qualifies: d > COME_M + 0.3 here.)
                for standoff in [m for m in COME_STANDOFFS_M if m < d - 0.3]:
                    res = self._drive(xy[0] - dx / d * standoff, xy[1] - dy / d * standoff,
                                      math.atan2(dy, dx), 'you', near=xy)
                    if res in ('ok', None):     # there, or cancelled
                        break
                if res != 'ok':
                    return res
            return 'ok' if self._look_at(xy, 'person') is not None else None
        finally:
            self.eyes.stop()

    def _follow(self, ctx):
        """Keep FOLLOW_GAP_M behind the asker: 'lost' when out of sight for
        FOLLOW_LOST_S, None when stopped (the stop word), 'ok' at the time limit.

        A goal that fails (the spot behind them is taken, often by where they
        stood a moment ago, still in the depth map) is retried FOLLOW_BACKOFF_M
        further back, down to standing still and watching; the gap closes again
        once they've walked on. The head stays on them (nav_head yields)."""
        self.eyes.start()
        try:
            got = self._find_caller(ctx)
            if got is None:
                return None
            if not got:
                return "I can't see you"
            xy, s = got
            name, track = s.name, s.extra.get('track')
            self.act.stage('following you')
            self.act.say("OK, I'm following you.")
            seen_at, goal = time.monotonic(), None
            gap, failed_at = FOLLOW_GAP_M, None
            end = time.monotonic() + FOLLOW_MAX_S
            while time.monotonic() < end:
                if self.act.cancelled():
                    return None
                if time.monotonic() - seen_at > FOLLOW_LOST_S:
                    return 'lost'
                if goal is not None and self.nav.follow_state() == 'stopped':
                    self._not_stopped(STOPPED, 'while I was following you')
                self.nav.yield_head()
                found = self._track(name, track, xy)
                if found is not None:
                    s, new_xy = found
                    name, track = s.name or name, s.extra.get('track')
                    xy, seen_at = new_xy, time.monotonic()
                    self._center(s, 'person', timeout=0.3)
                    if failed_at is not None and math.hypot(
                            xy[0] - failed_at[0], xy[1] - failed_at[1]) > FOLLOW_RESET_M:
                        gap, failed_at = FOLLOW_GAP_M, None
                    if goal is not None and self.nav.follow_state() == 'failed':
                        gap, failed_at, goal = gap + FOLLOW_BACKOFF_M, xy, None
                        self.act.log(f'follow: that spot is blocked; trying {gap:.1f} m back')
                    robot = self.nav.pose()
                    if robot is not None:
                        dx, dy = xy[0] - robot[0], xy[1] - robot[1]
                        d = math.hypot(dx, dy)
                        if d > gap + 0.4:
                            g = (xy[0] - dx / d * gap, xy[1] - dy / d * gap)
                            if goal is None or math.hypot(g[0] - goal[0], g[1] - goal[1]) > 0.3:
                                goal = g
                                self.nav.go_nowait(g[0], g[1], math.atan2(dy, dx))
                        elif goal is not None:
                            self.nav.stop()
                            goal = None
                time.sleep(0.3)
            return 'ok'
        finally:
            self.nav.stop()
            self.eyes.stop()

    def _track(self, name, track, last_xy):
        """The followed person in the last second: same name, same track, or
        the person nearest where they were. (sighting, xy) or None."""
        best = None
        for s in reversed(self.eyes.detections(self._now() - 1.0)):
            if s.kind not in ('person', 'body'):
                continue
            same = (name and s.name == name) or \
                (track is not None and s.extra.get('track') == track)
            xy = self.eyes.locate(s)
            if xy is None:
                continue
            d = math.hypot(xy[0] - last_xy[0], xy[1] - last_xy[1])
            if same:
                return s, xy
            if d < 1.0 and (best is None or d < best[0]):
                best = (d, s, xy)
        return (best[1], best[2]) if best else None

    # --- talking ------------------------------------------------------------------------

    def _ask(self, question, ctx):
        """Ask, wait for the answer (once more if none). Sets ctx['answer']."""
        for attempt in range(2):
            if not self.act.say(question):
                return None
            self.act.stage(f'waiting for {ctx.get("who") or "an"} answer')
            answer = self.act.listen(LISTEN_S)
            if answer is None:
                return None
            if answer.strip():
                ctx['answer'] = answer.strip()
                return 'ok'
        ctx['answer'] = ''
        return 'ok'

    def _hand_over(self, text, ctx):
        if not self.act.say(text):
            return None
        reply = self.act.listen(HAND_OVER_S)
        if reply is None:
            return None
        if not reply.strip() or KEEP.search(reply.lower()):
            return 'kept'              # nothing said, or "no, wait": he keeps hold
        return self.act.release()

    def _take(self, text):
        """Hand out, wait to be given something, close on it."""
        self.act.stage('holding my hand out')
        kept = False
        try:
            res = self.act.reach()
            if res != 'ok':
                return res
            if not self.act.say(text):
                return None
            reply = self.act.listen(HAND_OVER_S)
            if reply is None:
                return None
            if not reply.strip() or NO.search(reply.lower()):
                return 'nothing'
            if not self.act.say('OK, closing my hand. Watch your fingers.'):
                return None
            res = self.act.grab()
            kept = res == 'ok'
            return 'nothing' if res == 'empty' else res
        finally:
            if not kept:            # stopped, refused or empty: never leave it closed
                self.act.put_away()

    def _tour(self, text, ctx):
        """Every place, nearest first (greedy), saying ``text`` at each."""
        left = {n: self.nav.places.poses(n) for n in self.nav.places.names()}
        left = {n: p for n, p in left.items() if p}
        visited, spots = [], []
        while left:
            robot = self.nav.pose() or (0.0, 0.0, 0.0)
            name = min(left, key=lambda n: math.hypot(left[n][0][0] - robot[0],
                                                      left[n][0][1] - robot[1]))
            spot = left.pop(name)[0]
            if not self._drawn(name) and any(
                    math.hypot(spot[0] - v[0], spot[1] - v[1]) < TOUR_SKIP_M for v in spots):
                continue
            res = self._drive(*self.nav.places.arrive(name)[0], f'the {name}', room=name)
            if res is None:
                return None
            if res != 'ok':
                self.act.log(f'{res}; skipping the {name}')
                continue
            if not self.act.say(text):
                return None
            visited.append(name)
            spots.append(spot)
        if not visited:
            return "I couldn't get to any of the rooms"
        ctx['visited'] = ', '.join(visited)
        return 'ok'

    # --- things -------------------------------------------------------------------------

    def _spot_detect(self, what):
        """Best box of ``what`` in view now: a Sighting (kind 'object') or None;
        False if the detector isn't there."""
        best = None
        for _ in range(SEEK_TRIES):
            if self.act.cancelled():
                return None
            snap = self.act.detect(what)
            if 'error' in snap:
                return False
            for d in snap.get('detections', []):
                if d['score'] >= SEEK_SCORE and (best is None or d['score'] > best[0]):
                    best = (d['score'], Sighting(
                        name=what, kind='object', box=(d['x0'], d['y0'], d['x1'], d['y1']),
                        stamp=snap.get('stamp') or self._now(),
                        head_yaw=(self.act.head() or [0.0])[0]))
            if best is not None:
                return best[1]
            time.sleep(0.3)
        return None

    def _look_at_height(self, xy, z):
        """Head toward a map point at height z (pitch down + from the eyes)."""
        robot = self.nav.pose()
        if robot is None:
            return True
        d = max(0.3, math.hypot(xy[0] - robot[0], xy[1] - robot[1]))
        bearing = math.remainder(math.atan2(xy[1] - robot[1], xy[0] - robot[0]) - robot[2],
                                 2 * math.pi)
        pitch = math.atan2(CAMERA_HEIGHT_M - z, d)
        return self.act.look(hm.YAW_SIGN * bearing, max(-0.3, min(0.6, pitch)), HEAD_TIMEOUT_S)

    def _seek(self, ctx):
        """True found (head on it), False not found, None cancelled, or why."""
        what = ctx['what']
        self.eyes.start()
        try:
            for x, y, z, place in ctx.get('object_spots') or []:
                self.act.stage(f'checking for the {what} where I last saw it')
                if self._approach((x, y), f'the {what}', standoff=SEEK_STANDOFF_M,
                                  near_enough=SEEK_STANDOFF_M + 0.6) is None:
                    return None
                if self._look_at_height((x, y), z) is None:
                    return None
                hit = self._spot_detect(what)
                if hit is None and self.act.cancelled():
                    return None
                if hit is False:
                    return "my object detector isn't running"
                if hit:
                    ctx['found_place'] = place or ctx.get('place') or 'here'
                    return self._center(hit, None)
                self.act.log(f'no {what} at ({x:.1f}, {y:.1f}) any more')
                if getattr(self.nav, 'objects', None) is not None:
                    self.nav.objects.forget(what, near=(x, y))
            for place in ctx.get('search') or []:
                spots = self.nav.places.poses(place)
                if not spots:
                    continue
                # Not from the door: small things are only recognized near by.
                res = self._drive(*spots[0], f'the {place}', room=place)
                if res is None:
                    return None
                if res != 'ok':
                    continue
                self.act.stage(f'looking for the {what} in the {place}')
                for yaw in hm.room_sweep_yaws():
                    for pitch in SEEK_PITCHES:
                        if self.act.look(yaw, pitch, HEAD_TIMEOUT_S) is None:
                            return None
                        hit = self._spot_detect(what)
                        if hit is False:
                            return "my object detector isn't running"
                        if hit is None:
                            if self.act.cancelled():
                                return None
                            continue
                        ctx['found_place'] = place
                        xy = self.eyes.locate(hit)
                        if xy is not None:
                            if self._approach(xy, f'the {what}', standoff=SEEK_STANDOFF_M,
                                              near_enough=SEEK_STANDOFF_M + 0.6) is None:
                                return None
                            again = self._spot_detect(what) if self._look_at_height(
                                xy, 0.5) is not None else None
                            if again:
                                hit = again
                        return self._center(hit, None)
            ctx['place'] = 'house'
            return False
        finally:
            self.eyes.stop()

    def _spot(self, prompt, ctx):
        """Who and what is in front of him, faces first, then the floor."""
        self.act.stage('looking who is there')
        names, things, dogs = [], {}, False
        for pitch in SPOT_PITCHES:
            if self.act.look(0.0, pitch, HEAD_TIMEOUT_S) is None:
                return None
            since = self._now()
            if not self._dwell(SPOT_DWELL_S):
                return None
            for s in self.eyes.detections(since):
                if s.name and s.name not in names:
                    names.append(s.name)
                    dogs = dogs or s.kind == 'pet'
            snap = self.act.detect(prompt)
            if 'error' in snap:
                return "my object detector isn't running"
            for d in snap.get('detections', []):
                if d['score'] >= SPOT_SCORE:
                    things[d['label']] = max(d['score'], things.get(d['label'], 0.0))
        parts = list(names)
        if not names and 'a person' in things:
            parts.append("someone I don't recognize")
        parts += [t for t in things if t != 'a person' and not (dogs and t == 'a dog')]
        ctx['report'] = f'I see {listed(parts)}.' if parts else "I don't see anyone."
        return 'ok'

    def _see(self, question, ctx, wide):
        """Take a picture of what is ahead (``wide``: ahead, left and right)
        and have the model that sees answer ``question`` from it. Sets
        {report}: words to say or send, nothing a later step goes by.

        'ok', None (cancelled) or why not. With no picture or no answer an
        earlier step's {report} (spot) stays and the errand goes on."""
        self.act.stage('taking a look')
        yield_head = getattr(self.nav, 'yield_head', lambda: None)
        shots, views = [], []
        for view, yaw in SEE_VIEWS if wide else SEE_VIEWS[:1]:
            yield_head()
            reached = self.act.look(yaw, SEE_PITCH, HEAD_TIMEOUT_S)
            if reached is None:
                return None
            if not reached and shots:      # the head didn't turn: the same view again
                continue
            if not self._dwell(SEE_SETTLE_S):
                return None
            shot = self.act.picture()
            if shot:
                shots.append(shot)
                views.append(view)
        if wide:
            yield_head()
            if self.act.look(0.0, SEE_PITCH, HEAD_TIMEOUT_S) is None:
                return None
        answer = None
        if shots:
            self.act.stage('working out what I see')
            asked = question or 'What do you see?'
            if len(shots) > 1:
                asked += f' (The pictures show, in order, what is {listed(views)}.)'
            answer = self.act.vision(asked, shots)
        if self.act.cancelled():
            return None
        report = one_line(answer)
        if report:
            ctx['report'] = report
            self.saw = True
        elif not ctx.get('report'):
            return "I couldn't get a look: " + (
                "what I saw made no sense to me in time" if shots
                else "there was no picture from my eyes")
        return 'ok'

    # --- house check --------------------------------------------------------------------

    def _patrol(self, ctx):
        """Every place, nearest first: look all round, note who is there."""
        names = _nearest_first(self.nav.places.names(), self.nav)
        report, visited = [], []
        self.eyes.start()
        try:
            for name in names:
                spots = self.nav.places.poses(name)
                if not spots or (not self._drawn(name) and any(
                        math.hypot(spots[0][0] - v[0], spots[0][1] - v[1]) < TOUR_SKIP_M
                        for v in visited)):
                    continue
                res = self._drive(*self.nav.places.arrive(name)[0], f'the {name}', room=name)
                if res is None:
                    return None
                if res != 'ok':
                    report.append(f"couldn't get into the {name}")
                    continue
                visited.append(spots[0])
                self.act.stage(f'checking the {name}')
                seen = {}
                for yaw in hm.room_sweep_yaws():
                    if self.act.look(yaw, 0.1, HEAD_TIMEOUT_S) is None:
                        return None
                    since = self._now()
                    end = time.monotonic() + PATROL_DWELL_S
                    while time.monotonic() < end:
                        if self.act.cancelled():
                            return None
                        time.sleep(0.1)
                    for s in self.eyes.detections(since):
                        # Only this room: not someone seen through a doorway.
                        xy = self.eyes.locate(s)
                        if xy is None or not self._in_place(name, spots[0], xy):
                            continue
                        seen[(s.kind, s.extra.get('track'), s.name)] = s
                report.append(self._room_summary(name, list(seen.values())))
            self.act.look(0.0, 0.0, HEAD_TIMEOUT_S)
        finally:
            self.eyes.stop()
        if not visited:
            return "I couldn't get to any of the rooms"
        ctx['report'] = '; '.join(report)
        return 'ok'

    def _drawn(self, name):
        """Is this place a room drawn on the map? Two rooms are two places
        however near each other; two spots may be the same one."""
        is_room = getattr(self.nav.places, 'is_room', None)
        return bool(is_room and is_room(name))

    def _in_place(self, name, spot, xy):
        """Is ``xy`` in the place: inside the room's outline, or near the spot
        of a place that has none."""
        in_room = getattr(self.nav.places, 'in_room', None)
        inside = in_room(name, *xy) if in_room is not None else None
        if inside is not None:
            return inside
        return math.hypot(xy[0] - spot[0], xy[1] - spot[1]) <= PATROL_ROOM_M

    @staticmethod
    def _room_summary(place, seen):
        names = sorted({s.name for s in seen if s.name})
        named_bodies = sum(1 for s in seen if s.kind == 'body' and s.name)
        strangers = {s.extra.get('track') for s in seen if s.kind == 'body' and not s.name}
        # A person seen both as a named face and an unnamed body is one person.
        faces = {s.name for s in seen if s.kind == 'person' and s.name}
        if faces and len(strangers) and named_bodies < len(faces):
            strangers = set(list(strangers)[len(faces) - named_bodies:])
        unknown_dogs = {s.extra.get('track') for s in seen if s.kind == 'pet' and not s.name}
        parts = list(names)
        if strangers:
            parts.append('someone I didn\'t recognize' if len(strangers) == 1
                         else f'{len(strangers)} people I didn\'t recognize')
        if unknown_dogs:
            parts.append('a dog I didn\'t recognize')
        if not parts:
            return f'the {place}: nobody'
        return f'the {place}: {listed(parts)}'
