"""GPU priority between the stack's heavy GPU processes.

The Orin's GPU runs one process at a time and rotates between the ones that
have work. How long a process may run before the next gets its turn is its
*timeslice*, and when several are busy each one's share of the GPU is its
timeslice over the sum. Everything starts with the driver default (about 2 ms),
so a GR00T inference that meets an LLM turn and stereo depth gets a third of
the GPU and takes three times as long.

This table sets the timeslice per process, highest priority first:

    groot  GR00T inference server   a late action chunk moves the robot late
    tts    speech synthesis         short bursts; a stall is an audible gap
    llm    MLC LLM server           a slow turn is only a slower reply
    fss    stereo depth + nvblox    takes what is left over

A process that is alone on the GPU runs at full speed whatever its timeslice;
the numbers matter only while two or more are busy. GPU processes that are not
listed (NanoOWL, senses, pet) keep the driver default, between llm and fss.

Measured 2026-12-12 with identical saturating loads, one per tier, as GPU work
done per second (the live stack was running underneath, so read the ratios):

    busy together        groot   tts   llm   fss
    all four               334   172    68    32
    groot + llm            474     -   100     -
    groot + llm + fss      457     -    96    32
    tts + llm                -   369   148     -
    llm + fss                -     -   364    72
    (all at the default: 110 each)

How it is applied: the driver library (libnvrm_gpu) reads
NVRM_GPU_CHANNEL_TIMESLICE, in microseconds, when a process opens the GPU.
Launch files pass gpu_priority_env(tier) as the process's additional_env, so
it takes effect when that process (re)starts and cannot be changed afterwards.
The driver accepts 1000 to 50000 (tsg_timeslice_min_us / _max_us in
/sys/devices/platform/17000000.gpu).

A share is all this gives: the lowest tier still gets some of a busy GPU, and
work that can wait steps back by itself (gpu_mode.py).

Not used, on purpose: NVRM_GPU_CHANNEL_INTERLEAVE (how often a process appears
in the rotation). With three or more tiers busy the lowest interleave level
ran long uninterrupted turns and overtook the tiers above it (same test: groot
407, tts 164, llm 52, fss 238), and setting it alone also halves the timeslice.
"""

# Microseconds, highest priority first. Keep the order: test_gpu_priority.py
# checks it, and that every tier is wired into its launch file.
GPU_TIMESLICE_US = {
    'groot': 50000,
    'tts': 15000,
    'llm': 6000,
    'fss': 1000,
}

GPU_TIMESLICE_ENV = 'NVRM_GPU_CHANNEL_TIMESLICE'

# The driver's limits (tsg_timeslice_min_us / tsg_timeslice_max_us).
GPU_TIMESLICE_MIN_US = 1000
GPU_TIMESLICE_MAX_US = 50000


def gpu_priority_env(tier):
    """Environment that gives a process the GPU timeslice of ``tier``.

    Pass it as ``additional_env`` to the launch action that starts the process
    (or a parent whose environment it inherits).
    """
    return {GPU_TIMESLICE_ENV: str(GPU_TIMESLICE_US[tier])}
