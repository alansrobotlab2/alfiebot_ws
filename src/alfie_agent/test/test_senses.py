import math
import time

import pytest

from alfie_agent import senses as sn


class World:
    def __init__(self, idle=True, answers=()):
        self.said, self.looks, self.came, self.pushed, self.asked = [], [], [], [], []
        self.acks = []
        self._idle, self.answers = idle, list(answers)
        self.now = 0.0
        self.pose = (0.0, 0.0, 0.0)
        self.places = {'kitchen': [(5.0, 0.0, 0.0)], 'hall': [(0.0, -4.0, 0.0)]}

    def make(self, wave_action='come', come_ok=True):
        self.come_ok = come_ok
        return sn.Senses(
            announce=lambda t, listen=False, urgent=False: self.said.append((t, listen, urgent)),
            idle=lambda: self._idle, look=self.looks.append,
            where=lambda: (self.pose, self.places, None) if self.pose else None,
            come=lambda c: (self.came.append(c),
                            {'ok': True} if self.come_ok else {'error': 'x'})[1],
            ask=lambda q, s: (self.asked.append(q),
                              self.answers.pop(0) if self.answers else '')[1],
            notify=self.pushed.append, log=lambda m: None, wave_action=wave_action,
            ack=lambda: self.acks.append(self.now),
            clock=lambda: self.now)


def wait_for(cond):
    end = time.time() + 2
    while not cond() and time.time() < end:
        time.sleep(0.01)
    assert cond()


def test_direction_and_place():
    assert sn.direction_words(0.1) == 'in front of me'
    assert sn.direction_words(math.pi) == 'behind me'
    assert sn.direction_words(1.2) == 'to my left' and sn.direction_words(-1.2) == 'to my right'
    places = {'kitchen': [(5, 0, 0)], 'hall': [(0, -4, 0)], 'here': [(0.5, 0, 0)]}
    assert sn.toward_place(0.0, (0, 0, 0), places) == 'kitchen'
    assert sn.toward_place(-math.pi / 2, (0, 0, 0), places) == 'hall'
    assert sn.toward_place(math.pi / 2, (0, 0, 0), places) is None


def test_sounds_urgent_now_others_when_free():
    w = World(idle=False)
    s = w.make()
    s.on_sound('smoke_alarm', 0.5, bearing=0.0)
    assert w.said == [('I hear a smoke alarm, toward the kitchen!', False, True)]
    assert w.pushed == ['I hear a smoke alarm, toward the kitchen'] and w.looks == [0.0]
    s.on_sound('doorbell', 0.4)
    s.on_sound('dog_bark', 0.6, bearing=-math.pi / 2)
    s.tick()
    assert len(w.said) == 1                         # busy: the doorbell waits
    w._idle = True
    s.tick()
    assert w.said[-1] == ("Someone's at the door, I heard the doorbell.", True, False)
    s.tick()
    assert len(w.said) == 2                         # barking is only noted
    heard = s.heard()['heard']
    assert [h['sound'] for h in heard] == ['dog bark', 'doorbell', 'smoke alarm']
    assert heard[0]['where'] == 'toward the hall'


def test_stale_when_free_is_dropped():
    w = World(idle=False)
    s = w.make()
    s.on_sound('knock', 0.5)
    w.now = sn.WHEN_FREE_STALE_S + 1
    w._idle = True
    s.tick()
    assert w.said == []


def test_wave_comes_or_answers():
    w = World()
    s = w.make()
    s.on_bodies([{'track': 3, 'name': 'Alan', 'waving': True, 'bearing': 0.4}])
    assert w.came == [{'name': 'Alan', 'bearing': 0.4, 'track': 3}] and w.said == []
    assert w.acks == [0.0]                           # acknowledged at once (eye blink)
    s.on_bodies([{'track': 3, 'name': 'Alan', 'waving': True, 'bearing': 0.4}])
    assert len(w.came) == 1                          # cooldown
    w.now = 5.0                                      # the same person under a new track id
    s.on_bodies([{'track': 9, 'name': '', 'waving': True, 'bearing': 0.4}])
    assert len(w.came) == 1
    w.now = 26.0
    s.on_bodies([{'track': 9, 'name': '', 'waving': True, 'bearing': 0.4}])
    assert len(w.came) == 2
    w2 = World()
    s2 = w2.make(come_ok=False)
    s2.on_bodies([{'track': 4, 'name': '', 'waving': True, 'bearing': -0.2}])
    assert w2.said == [('Yes?', True, False)] and w2.looks == [-0.2]
    w3 = World(idle=False)
    w3.make().on_bodies([{'track': 5, 'waving': True}])
    assert w3.came == [] and w3.said == [] and w3.acks == []


@pytest.mark.parametrize('answers,alarm', [(["I'm fine, just stretching"], False),
                                           (['help, I fell'], True),
                                           (['', ''], True)])
def test_lying_check(answers, alarm):
    w = World(answers=answers)
    s = w.make()
    body = {'track': 7, 'name': 'Mom', 'lying': True}
    s.on_bodies([body])
    assert w.asked == []
    w.now = sn.LYING_CHECK_S + 0.1
    s.on_bodies([body])
    wait_for(lambda: not s._checking and w.asked)
    assert w.asked[0] == 'Mom, are you OK?'
    assert bool(w.pushed) == alarm
    if alarm:
        assert w.said[-1] == ('Mom may have fallen and needs help!', False, True)
    w.now += 5
    s.on_bodies([body])
    time.sleep(0.05)
    assert len(w.asked) == (1 if answers[0] else 2)     # not asked again so soon


def test_classify_answer():
    assert sn.classify_answer("yes I'm okay") == 'fine'
    assert sn.classify_answer('no') == 'help'
    assert sn.classify_answer("no, I'm fine") == 'fine'
    assert sn.classify_answer('I fell and I can\'t get up') == 'help'
    assert sn.classify_answer('') is None
    assert sn.classify_answer('what did you say about the weather today') is None


def test_the_door_is_offered_or_checked():
    w = World()
    s = w.make()
    notes = []
    s.announce = lambda t, listen=False, urgent=False, note=None: (
        w.said.append(t), notes.append(note))
    mode, went = ['offer'], []
    s.door = lambda: mode[0]
    s.check_door = lambda heard: (went.append(heard), {'ok': True})[1]
    s.on_sound('knock', 0.4)
    s.tick()
    assert w.said[-1] == 'I heard knocking. Shall I go and look?' and 'check_door' in notes[-1]
    mode[0] = 'go'
    s.on_sound('knock', 0.4)                       # not sure enough to just go
    s.tick()
    assert went == [] and w.said[-1].endswith('Shall I go and look?')
    s.on_sound('doorbell', 0.7)
    assert went == ['doorbell'] and w.said[-1].endswith("I'll go and look.")
    mode[0] = None                                 # no place called front door
    s.on_sound('knock', 0.9)
    s.tick()
    assert w.said[-1] == 'I heard knocking.' and notes[-1] is None
