"""
jobs — the night jobs, in the order a pass runs them.

The order is a rule, not a preference:

  1. ``housekeeping`` copies the memory files to a snapshot before anything of
     the pass can change them (the restore point for every later job);
  2. ``measure`` counts what is there before this night's changes, so its
     daily row shows what the previous day left;
  3. ``consolidate`` asks the model which facts to retire and writes proposals
     (it changes no fact);
  4. ``verify`` gives each proposed retirement a second, narrow look by the
     model and stamps its verdict on the item, before ``apply`` reads them (it
     changes no fact either);
  5. ``apply`` is the only job that changes facts, from proposals: approved
     ones always, the automatic ones only in ``armed`` mode;
  6. ``digest`` writes one note per finished day for the next conversations.

Time caps: the model jobs get the long ones. A cap only bites at a job's next
model request (``night.Ctx.ask``); what a job wrote before it stands.
``night_max_requests`` (20) keeps ``consolidate`` well inside its 900 s: a
request of about 1,500 prompt tokens takes a few seconds on the Orin.
``verify``'s requests are short (one or two facts, a one-word answer or one
sentence; one to three requests an item), so its ``night_verify_max_requests``
(300) mostly fits the same cap; what does not waits for the next pass.
"""
from alfie_agent import night
from alfie_agent.night_jobs import apply as apply_job
from alfie_agent.night_jobs import consolidate, digest, housekeeping, measure, verify

# (name, module, needs the model, time cap in seconds)
ORDER = (
    ("housekeeping", housekeeping, False, 120.0),
    ("measure", measure, False, 120.0),
    ("consolidate", consolidate, True, 900.0),
    ("verify", verify, True, 900.0),
    ("apply", apply_job, False, 120.0),
    ("digest", digest, True, 600.0),
)


def build(config=None):
    """The job list for ``night.Runner``, in pass order. ``config`` is not
    read here: the jobs read the ``night_*`` settings from ``ctx.config``."""
    return [night.Job(name, module.run, needs_llm=needs_llm, cap_s=cap_s)
            for name, module, needs_llm, cap_s in ORDER]
