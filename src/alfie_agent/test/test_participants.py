"""participants.py: who said this turn, and noticing when the speaker changes."""
from alfie_agent import harness
from alfie_agent.attention import Attention, FaceObs
from alfie_agent.participants import (UNKNOWN_VOICE, Roster, render_history,
                                      user_turn)


def face(tid, cx, name='', width=0.08, facing=0.9):
    return FaceObs(tid, name, cx, width, facing)


def utt(faces, bearing_at=None, off=None):
    """An attention.Utterance: ``faces`` in view; a speech bearing at image x
    ``bearing_at``, or ``off`` radians (away from every face)."""
    att = Attention()
    t = 100.0
    while t <= 102.0:
        att.add_faces(t, faces)
        t += 0.25
    if bearing_at is not None:
        for i in range(3):
            att.add_bearing(100.5 + 0.1 * i, att.face_bearing(bearing_at))
    if off is not None:
        for i in range(3):
            att.add_bearing(100.5 + 0.1 * i, off)
    return att.utterance(100.0, 102.0)


ALAN, DANNY = face(1, 0.5, 'Alan'), face(2, 0.15, 'Danny')


def turn(roster, voice, u=None, now=0.0, in_view=()):
    sp = roster.hear(voice, u, now, in_view=in_view)
    roster.record(sp, now)
    return sp


def test_voice_and_face_agree():
    sp = turn(Roster(), 'Alan', utt([ALAN]))
    assert (sp.name, sp.basis, sp.line) == ('Alan', 'voice+face', '(Speaking: Alan)')
    assert sp.facts_for == 'Alan'


def test_voice_alone_names_the_speaker():
    sp = turn(Roster(), 'Alan')
    assert (sp.name, sp.basis) == ('Alan', 'voice')
    # ...also when the speech came from a face too small to recognize.
    sp = turn(Roster(), 'Alan', utt([face(1, 0.5, '')]))
    assert (sp.name, sp.basis) == ('Alan', 'voice')


def test_face_beats_a_voice_that_names_someone_out_of_view():
    # 2026-12-05: Alan, alone and centred, was heard as "Danny" and called Danny.
    sp = turn(Roster(), 'Danny', utt([ALAN], bearing_at=0.5))
    assert (sp.name, sp.basis) == ('Alan', 'face')
    assert sp.line == '(Speaking: Alan, recognized by face)'


def test_voice_and_face_disagree_without_a_bearing():
    # Danny could be talking from off camera: nobody is named.
    sp = turn(Roster(), 'Danny', utt([ALAN]))
    assert sp.name == '' and sp.basis == 'conflict'
    assert sp.line == ("(Speaker not identified: could be Alan or Danny. "
                       "Don't use a name.)")
    assert sp.label == '(Speaker not identified)'
    assert sp.facts_for == UNKNOWN_VOICE


def test_voice_and_face_disagree_with_both_in_view():
    sp = turn(Roster(), 'Danny', utt([ALAN, DANNY], bearing_at=0.5))
    assert sp.name == '' and sp.maybe == ('Alan', 'Danny')


def test_speaker_change_is_said():
    r = Roster()
    both = [ALAN, DANNY]
    assert turn(r, 'Danny', utt(both, bearing_at=0.15), now=0.0).line == '(Speaking: Danny)'
    sp = turn(r, 'Alan', utt(both, bearing_at=0.5), now=10.0)
    assert sp.changed_from == 'Danny'
    assert sp.line == '(Speaking: Alan now, not Danny.)'
    assert sp.label == '(Speaking: Alan)'
    # Same speaker again: no fuss.
    assert turn(r, 'Alan', utt(both, bearing_at=0.5), now=20.0).line == '(Speaking: Alan)'
    # Back to Danny, voice too short to tell, picked out by the bearing.
    sp = turn(r, '', utt(both, bearing_at=0.15), now=30.0)
    assert sp.line == '(Speaking: Danny now, not Alan; recognized by face.)'
    assert r.names() == ['Alan', 'Danny']


def test_only_face_in_view_is_a_guess():
    r = Roster()
    sp = turn(r, UNKNOWN_VOICE, utt([ALAN]))
    assert (sp.name, sp.likely, sp.basis) == ('', 'Alan', 'only-face')
    assert sp.line == '(Speaking: probably Alan)'
    assert sp.facts_for == 'Alan'
    assert r.names() == []          # a guess is not a participant yet


def test_short_followup_continues_the_last_speaker():
    r = Roster()
    turn(r, 'Alan', now=0.0)
    sp = turn(r, '', now=12.0)                      # "yes please": too short for voice ID
    assert (sp.likely, sp.basis, sp.line) == ('Alan', 'continuing',
                                              '(Speaking: probably Alan)')
    # ...but not after a long gap,
    sp = turn(r, '', now=12.0 + 60.0)
    assert sp.who == '' and sp.line == "(Speaker not identified: don't assume it is Alan.)"
    # ...nor when the voice was long enough to check and matched nobody,
    r = Roster()
    turn(r, 'Alan', now=0.0)
    sp = turn(r, UNKNOWN_VOICE, now=5.0)
    assert sp.who == '' and sp.line == "(Voice not recognized: don't assume who is speaking.)"
    assert sp.facts_for == UNKNOWN_VOICE


def test_followup_does_not_continue_with_someone_else_about():
    r = Roster()
    turn(r, 'Danny', utt([ALAN, DANNY], bearing_at=0.15), now=0.0)
    # Both still in view and the bearing can't choose between them.
    two = [face(1, 0.48, 'Alan'), face(2, 0.52, 'Danny')]
    sp = turn(r, '', utt(two, bearing_at=0.5), now=8.0)
    assert sp.who == ''
    assert sp.line == ("(Speaker not identified: could be Alan or Danny. "
                       "Don't use a name.)")
    # The last speaker in view, but the speech came from somewhere else.
    r = Roster()
    turn(r, 'Alan', utt([ALAN]), now=0.0)
    sp = turn(r, '', utt([ALAN], off=2.6), now=8.0)
    assert sp.who == '' and "don't assume it is Alan" in sp.line
    # A stranger's face in view.
    r = Roster()
    turn(r, 'Alan', now=0.0)
    sp = turn(r, '', utt([ALAN, face(3, 0.85, '')]), now=8.0)
    assert sp.who == ''


def test_nothing_to_say_when_nobody_was_ever_named():
    sp = turn(Roster(), '')
    assert sp.line == '' and sp.label == '' and sp.facts_for == ''


def test_reset_forgets_the_conversation():
    r = Roster()
    turn(r, 'Danny', now=0.0)
    r.reset()
    sp = turn(r, '', now=5.0)
    assert sp.who == '' and sp.line == '' and r.names() == []


def test_history_keeps_who_said_what():
    r = Roster()
    turns = []
    for text, voice, now in (('I love Pluto.', 'Danny', 0.0),
                             ('What did she say?', 'Alan', 10.0),
                             ('Hello?', UNKNOWN_VOICE, 20.0)):
        turns.append(user_turn(text, turn(r, voice, now=now)))
        turns.append({"role": "assistant", "content": "ok"})
    msgs = render_history(turns)
    assert [m["content"] for m in msgs if m["role"] == "user"] == [
        '(Speaking: Danny)\nI love Pluto.',
        '(Speaking: Alan)\nWhat did she say?',
        '(Speaker not identified)\nHello?']
    assert all(set(m) == {"role", "content"} for m in msgs)
    # The stored text stays what was said (merging and trimming compare it).
    assert turns[0]["content"] == 'I love Pluto.'
    assert harness.budget_trim(turns, 10_000) == turns


def test_summarizer_lines_are_attributed():
    r = Roster()
    turns = [user_turn('I love Pluto.', turn(r, 'Danny', now=0.0)),
             {"role": "assistant", "content": "Me too."},
             user_turn('Yes.', turn(r, '', now=5.0)),
             {"role": "assistant", "content": "Good."},
             user_turn('Who is that?', turn(r, UNKNOWN_VOICE, now=9.0)),
             {"role": "assistant", "content": "Not sure."}]
    text, labelled = harness._transcript(turns)
    assert labelled and text.splitlines() == [
        'Danny: I love Pluto.', 'Alfie: Me too.',
        'Danny (probably): Yes.', 'Alfie: Good.',
        'Someone: Who is that?', 'Alfie: Not sure.']
    plain, labelled = harness._transcript([{"role": "user", "content": "hi"}])
    assert not labelled and plain == 'User: hi'


def test_seeing_line_says_where_each_person_is():
    import types

    from alfie_agent.agent_node import AgentNode
    node = types.SimpleNamespace(_faces_seen={'Alan': (0.0, 0.5), 'Danny': (0.0, 0.1)})
    placed = AgentNode._placed(node, ['Alan', 'Danny'])
    assert placed == ['Alan ahead', 'Danny to your left']
    assert AgentNode._seeing_line(placed, 0) == \
        '(Seeing: Alan ahead, and Danny to your left.)'
    # One face: nothing to tell apart.
    assert AgentNode._placed(node, ['Alan']) == ['Alan']
    assert AgentNode._placed(node, ['Alan'], unknown=1) == ['Alan ahead']
