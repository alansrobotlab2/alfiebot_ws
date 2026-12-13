"""gpu_priority: the tier order, the driver's limits, and that each tier is
wired into the launch file that starts its process."""
import os

import pytest

from alfie_bringup import gpu_priority as gp

LAUNCH_DIR = os.path.join(os.path.dirname(__file__), '..', 'launch')

# tier -> (launch file that starts the process, the text that applies the tier)
WIRING = {
    'groot': ('bringup_groot_server.launch.py', "GPU_TIMESLICE_US['groot']"),
    'tts': ('bringup_audio.launch.py', "gpu_priority_env('tts')"),
    'llm': ('bringup_agent.launch.py', "gpu_priority_env('llm')"),
    'fss': ('bringup_depth.launch.py', "gpu_priority_env('fss')"),
}


def test_order_is_groot_tts_llm_fss():
    assert list(gp.GPU_TIMESLICE_US) == ['groot', 'tts', 'llm', 'fss']
    slices = list(gp.GPU_TIMESLICE_US.values())
    assert slices == sorted(slices, reverse=True)
    assert len(set(slices)) == len(slices)


def test_timeslices_are_ones_the_driver_accepts():
    for tier, us in gp.GPU_TIMESLICE_US.items():
        assert isinstance(us, int), tier
        assert gp.GPU_TIMESLICE_MIN_US <= us <= gp.GPU_TIMESLICE_MAX_US, tier


def test_env_is_the_timeslice_variable_as_a_string():
    assert gp.gpu_priority_env('llm') == {
        'NVRM_GPU_CHANNEL_TIMESLICE': str(gp.GPU_TIMESLICE_US['llm'])}
    with pytest.raises(KeyError):
        gp.gpu_priority_env('no_such_tier')


@pytest.mark.parametrize('tier', list(gp.GPU_TIMESLICE_US))
def test_every_tier_is_wired_into_its_launch_file(tier):
    launch_file, text = WIRING[tier]
    with open(os.path.join(LAUNCH_DIR, launch_file)) as f:
        assert text in f.read(), f'{launch_file} does not apply the {tier} tier'
