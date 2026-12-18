"""agent_settings.py: private settings can be filled in, and can't stop a start."""
from alfie_bringup import agent_settings


def _load(tmp_path, text):
    path, log = tmp_path / 'settings.yaml', []
    path.write_text(text)
    return agent_settings.load(str(path), log=log.append), log


def test_blank_and_missing_are_left_out(tmp_path):
    assert agent_settings.load(str(tmp_path / 'none.yaml')) == {}
    got, log = _load(tmp_path, 'weather_location: ""\nnotify_url:\n')
    assert got == {} and log == []


def test_filled_in_ones_are_passed(tmp_path):
    got, log = _load(tmp_path, 'weather_location: 97201\nnotify_photo: true\ndoor_action: go\n')
    assert got == {'weather_location': '97201', 'notify_photo': True, 'door_action': 'go'}
    assert log == []


def test_mistakes_are_logged_not_passed(tmp_path):
    got, log = _load(tmp_path, 'door_action: run\nnotify_photo: sure\nfoo: 1\n'
                               'weather_units: celsius\n')
    assert got == {'weather_units': 'celsius'} and len(log) == 3
    assert _load(tmp_path, 'a: [')[0] == {} and _load(tmp_path, 'just text')[0] == {}


def test_the_night_jobs_can_be_set(tmp_path):
    got, log = _load(tmp_path, 'night_consolidate_mode: armed\nnight_enabled: false\n')
    assert got == {'night_consolidate_mode': 'armed', 'night_enabled': False} and log == []
    got, log = _load(tmp_path, 'night_consolidate_mode: yes\nnight_enabled: off-ish\n')
    assert got == {} and len(log) == 2
