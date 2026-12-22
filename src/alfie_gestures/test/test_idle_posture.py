"""gesture_node: which posture the arms idle in."""
from types import SimpleNamespace

from alfie_gestures.gesture_node import GestureNode


def pick(want, back, quiet='hanging'):
    n = SimpleNamespace(quiet_posture=quiet, back_margin=0.03,
                        postures=SimpleNamespace(min_back={'folded': 0.0, 'hanging': 0.285}))
    return GestureNode._idle_posture(n, want, back)


def test_hanging_at_the_backs_rest_height():
    assert pick('hanging', 0.34) == 'hanging'


def test_folded_where_the_back_watch_would_fold_them_again():
    assert pick('hanging', 0.30) == 'folded'
    assert pick('hanging', 0.10) == 'folded'


def test_a_folded_setting_still_works():
    assert pick('folded', 0.34, quiet='folded') == 'folded'
