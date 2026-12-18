"""
jobs — the night jobs, in the order a pass runs them.

The order is a rule, not a preference:

  1. ``housekeeping`` copies the memory files to a snapshot before anything of
     the pass can change them (the restore point for every later job);
  2. ``measure`` counts what is there before this night's changes, so its
     daily row shows what the previous day left;
  3. ``consolidate`` asks the model which facts to retire and writes proposals
     (it changes no fact);
  4. ``apply`` is the only job that changes facts, from proposals: approved
     ones always, the automatic ones only in ``armed`` mode;
  5. ``digest`` writes one note per finished day for the next conversations.

Time caps: the two model jobs get the long ones. A cap only bites at a job's
next model request (``night.Ctx.ask``); what a job wrote before it stands.
``night_max_requests`` (20) keeps ``consolidate`` well inside its 900 s: a
request of about 1,500 prompt tokens takes a few seconds on the Orin.
"""
from alfie_agent import night
from alfie_agent.night_jobs import apply as apply_job
from alfie_agent.night_jobs import consolidate, digest, housekeeping, measure

# (name, module, needs the model, time cap in seconds)
ORDER = (
    ("housekeeping", housekeeping, False, 120.0),
    ("measure", measure, False, 120.0),
    ("consolidate", consolidate, True, 900.0),
    ("apply", apply_job, False, 120.0),
    ("digest", digest, True, 600.0),
)


def build(config=None):
    """The job list for ``night.Runner``, in pass order.

    ``config`` may carry ``night_cap_<name>_s`` to change one job's time cap
    (for a hand run); the jobs themselves read the rest of the ``night_*``
    settings from ``ctx.config``.
    """
    config = config or {}
    out = []
    for name, module, needs_llm, cap_s in ORDER:
        try:
            cap_s = float(config.get(f"night_cap_{name}_s", cap_s))
        except (TypeError, ValueError):
            pass
        out.append(night.Job(name, module.run, needs_llm=needs_llm, cap_s=cap_s))
    return out
