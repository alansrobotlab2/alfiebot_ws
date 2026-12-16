"""
activity — what Alfie's body is doing, as lines for the model.

Behaviours start without the LLM: a wave starts ``come_here``, a timer runs a
skill, an operator runs the GR00T policy from ``ab_trial.py``. The model only
thinks when someone speaks, so each turn's message carries what is going on
(``describe``), the way it carries ``(Around you: ...)``: what is running,
what started it, how far along it is, what ended in the last few minutes and
how to stop each thing. Without it, Alfie asked "why are you rolling around?"
in the middle of a wave-started come_here answered that he didn't know
(conversation log 2026-12-11 18:05).

``Body.activity()`` builds the snapshot; this module only words it, so it is
tested without ROS.

Snapshot keys (all optional):
  plan     the plan he is working through, worded (plan.Plan.describe)
  task     {"what", "origin", "elapsed_s", "stage", "limit_s"} the running skill or errand
  policy   {"task"} the GR00T policy running with no skill of Alfie's behind it
  head     label of a head motion playing outside a task
  holding  True while the arms hold something
  watches  [{"who", "place", "left_s"}] "tell me when you see ..." watches
  timers   [{"label", "remaining_s", "runs"}]
  recent   [{"ago_s", "text"}] what ended lately, oldest first
"""

RECENT_S = 300.0      # ends and stops older than this are not mentioned
RECENT_MAX = 3


def ago(seconds):
    """A duration as spoken: '12 s', '4 min', '2 h 5 min'."""
    s = max(0, int(round(seconds)))
    if s < 60:
        return f'{s} s'
    if s < 3600:
        return f'{s // 60} min'
    h, m = divmod(s // 60, 60)
    return f'{h} h {m} min' if m else f'{h} h'


def describe(snap):
    """The snapshot as '(...)' lines for the user message; '' when nothing is
    going on and nothing ended lately."""
    if not snap:
        return ''
    lines = [snap['plan']] if snap.get('plan') else []
    task = snap.get('task')
    if task:
        why = f" because {task['origin']}" if task.get('origin') else ''
        stage = f"; now {task['stage']}" if task.get('stage') else ''
        lines.append(f"(Doing now: {task['what']}, started {ago(task.get('elapsed_s', 0))} "
                     f"ago{why}{stage}. It is you doing this; if asked to stop or cancel it, "
                     f"call task with action stop.)")
    policy = snap.get('policy')
    if policy:
        what = f' "{policy["task"]}"' if policy.get('task') else ''
        lines.append(f"(Doing now: the GR00T policy is moving your arms{what}; it was started "
                     f"from outside, not by a skill of yours. task action stop stops it.)")
    if snap.get('head') and not task:
        lines.append(f"(Moving your head: {snap['head']}.)")
    if snap.get('holding'):
        lines.append("(Holding something in your grippers; the let_go skill releases it.)")
    watches = snap.get('watches') or []
    if watches:
        each = '; '.join(
            f"{w['who']}" + (f" in the {w['place']}" if w.get('place') else '')
            + f" ({ago(w.get('left_s', 0))} left)" for w in watches)
        lines.append(f"(Watching for: {each}. task action stop_watching with who cancels one.)")
    timers = snap.get('timers') or []
    if timers:
        each = '; '.join(
            f"{t['label']}" + (f" (runs {t['runs'].replace('_', ' ')})" if t.get('runs') else '')
            + f" in {ago(t.get('remaining_s', 0))}" for t in timers)
        lines.append(f"(Timers: {each}. timer action cancel stops one.)")
    recent = [r for r in snap.get('recent') or [] if r.get('ago_s', 0) <= RECENT_S]
    if recent:
        each = '; '.join(f"{ago(r['ago_s'])} ago {r['text']}" for r in recent[-RECENT_MAX:])
        lines.append(f"(Lately: {each}.)")
    return '\n'.join(lines)
