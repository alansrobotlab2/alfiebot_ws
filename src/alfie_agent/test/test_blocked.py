"""blocked.py, and what navigation.py makes of the guard and the localizer."""
import threading
import types

import pytest

from alfie_agent import navigation
from alfie_agent.blocked import Blocked, parse

HELD = 'obstacle 0.02 m ahead, on the left'


def feed(b, texts):
    return [(t, said) for t, text in texts if (said := b.update(text, t))]


def test_parse():
    assert parse(HELD) == (0.02, 'ahead', 'left')
    assert parse('obstacle 0.30 m ahead') == (0.30, 'ahead', '')
    assert parse('obstacle 0.03 m behind') == (0.03, 'behind', '')
    assert parse('not looking') is None and parse('clear') is None and parse('') is None


def test_he_asks_for_room_once_after_ten_seconds():
    got = feed(Blocked(), [(float(t), HELD) for t in range(0, 40)])
    assert [t for t, _ in got] == [10.0]
    assert 'on my left' in got[0][1]


def test_he_asks_again_only_after_a_minute():
    got = feed(Blocked(), [(float(t), HELD) for t in range(0, 100)])
    assert [t for t, _ in got] == [10.0, 70.0]


def test_a_recovery_in_between_does_not_start_the_count_over():
    # As recorded on 2026-12-21: held, silence, a look behind, held.
    texts = [(0.0, HELD), (6.0, HELD), (12.0, 'not looking'), (13.0, 'obstacle 0.03 m behind'),
             (18.0, HELD)]
    assert [t for t, _ in feed(Blocked(), texts)] == [18.0]


@pytest.mark.parametrize('between', ['clear', 'obstacle 0.30 m ahead'])
def test_getting_on_starts_the_count_over(between):
    texts = [(0.0, HELD), (8.0, between), (9.0, HELD), (15.0, HELD)]
    assert feed(Blocked(), texts) == []


def test_a_new_block_much_later_counts_from_its_own_start():
    assert feed(Blocked(), [(0.0, HELD), (300.0, HELD), (305.0, HELD)]) == []


def test_close_is_only_about_now_and_ahead():
    b = Blocked()
    assert not b.close(0.0)
    b.update('obstacle 0.30 m ahead', 1.0)
    assert b.close(1.5) and not b.close(9.0)
    b.update('obstacle 0.05 m behind', 2.0)
    assert not b.close(2.0)
    b.update('clear', 3.0)
    assert not b.close(3.0)


# --- the localizer's word ----------------------------------------------------------


def nav(ready=True):
    n = navigation.Navigation.__new__(navigation.Navigation)
    n._lock = threading.Lock()
    n._info_t = n._ref_id = n._where = None
    n._localized, n._asked_t = False, -1e9
    n.asked = []
    n._localize = types.SimpleNamespace(service_is_ready=lambda: ready, call_async=n.asked.append)
    return n


def info(ref_id, loop=0):
    return types.SimpleNamespace(ref_id=ref_id, loop_closure_id=loop)


def said(state):
    return types.SimpleNamespace(data='{"state": "%s"}' % state)


def test_the_latched_ok_survives_rtabmaps_first_update():
    n = nav()
    n._on_localization(said('ok'))
    n._on_info(info(5000))
    assert n.localized()


def test_a_restarted_rtabmap_still_drops_it():
    n = nav()
    n._on_localization(said('ok'))
    n._on_info(info(5000))
    n._on_info(info(4000))
    assert not n.localized()


def test_not_having_heard_from_the_localizer_he_asks_it():
    n = nav()
    n._on_info(info(5000))
    assert not n.localized()
    assert n.localize() and len(n.asked) == 1 and n.localizing()


def test_without_a_localizer_looking_round_is_up_to_him():
    assert not nav(ready=False).localize()
    n = nav()
    n._on_localization(said('off'))
    assert not n.localize() and n.asked == []
