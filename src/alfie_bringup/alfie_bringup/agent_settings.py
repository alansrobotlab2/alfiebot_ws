"""
agent_settings - this household's own settings for the agent, kept out of git.

The repository is shared, and where Alfie lives or which address his messages go
to is nobody else's business. ``~/.alfie_agent/settings.yaml`` holds them as
plain ``name: value`` lines; bringup_agent.launch.py passes the ones that are
filled in to agent_node. Blank, unknown or wrongly typed ones are left out with
a note on the launch log, so a typo there can't keep the agent from starting.
"""
import os

import yaml

PATH = '~/.alfie_agent/settings.yaml'
CHOICES = {
    'weather_units': ('fahrenheit', 'celsius'),
    'notify_style': ('json', 'ntfy'),
    'door_action': ('offer', 'go', 'announce'),
    'wave_action': ('come', 'answer'),
    # Night jobs (alfie_agent README "Night jobs"): 'armed' lets the night
    # carry out its automatic proposals; 'plan' only proposes.
    'night_consolidate_mode': ('plan', 'armed'),
}
TEXT = ('weather_location', 'notify_url', 'lloyd_url', 'primary_user') + tuple(CHOICES)
FLAGS = ('notify_photo', 'night_enabled')


def load(path=PATH, log=print):
    """The settings that are filled in, as agent_node parameters."""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        return {}
    try:
        with open(path) as f:
            raw = yaml.safe_load(f) or {}
        if not isinstance(raw, dict):
            raise ValueError('expected name: value lines')
    except (OSError, ValueError, yaml.YAMLError) as e:
        log(f'{path} ignored: {e}')
        return {}
    out = {}
    for name, value in raw.items():
        if value is None or value == '':
            continue
        if name in FLAGS and isinstance(value, bool):
            out[name] = value
        elif name in TEXT and not isinstance(value, (dict, list, bool)) \
                and str(value) in CHOICES.get(name, (str(value),)):
            out[name] = str(value)
        else:
            log(f'{path}: {name} ignored (unknown, or not a value it takes)')
    return out
