"""Libra voice markup: <style:...> per reply, sound tags inline (speakable.py)."""
import pytest

from alfie_agent.harness import SpokenFilter
from alfie_agent.speakable import (ClauseStream, as_seen, strip_voice_tags, take_gesture,
                                   take_style)


def test_take_style_drops_closing_and_broken_markers():
    assert take_style("<style:cheerful>Got it.</style:cheerful>") == ("cheerful", "Got it.")
    assert take_style("Starting now.</style:cheerful>") == (None, "Starting now.")
    assert take_style("</style:wry>") == (None, "")
    assert take_style("<style:sad</style> I tried.") == (None, "I tried.")
    assert take_style("In style, <laugh> as  ever.") == (None, "In style, <laugh> as  ever.")


def test_take_style_reads_and_removes_the_marker():
    assert take_style("<style:excited> We found the can!") == ("excited", "We found the can!")
    assert take_style("<style: calm slow>Okay.") == ("calm slow", "Okay.")
    assert take_style("<Style=Whispering> shh") == ("whispering", "shh")
    assert take_style("No marker here.") == (None, "No marker here.")
    assert take_style("<style:sad>") == ("sad", "")


def test_take_gesture_reads_and_removes_the_tag():
    assert take_gesture("<g:wave> Hi there!") == ("wave", "Hi there!")
    assert take_gesture("I have no idea <g:Shrug>, sorry.") == ("shrug", "I have no idea, sorry.")
    assert take_gesture("<gesture=think> Hmm.") == ("think", "Hmm.")
    assert take_gesture("Ha <laugh> no gesture.") == (None, "Ha <laugh> no gesture.")
    assert take_gesture("<style:sad> Oh.") == (None, "<style:sad> Oh.")


def test_gesture_tags_survive_the_stream_filters_split_across_deltas():
    f, cs, out = SpokenFilter(), ClauseStream(), []
    for d in ["Hi there <g:wa", "ve>! Nice to ", "meet you."]:
        out += cs.feed(f.feed(d))
    out += cs.feed(f.flush()) + cs.flush()
    assert take_gesture(out[0]) == ("wave", "Hi there!")


def test_sound_tags_are_not_style_markers():
    assert take_style("Ha <laugh> that's good.") == (None, "Ha <laugh> that's good.")


def test_strip_voice_tags():
    assert strip_voice_tags("<style:wry> Oh <chuckle> sure.") == "Oh sure."
    assert strip_voice_tags("") == ""


def test_tags_survive_the_stream_filters_split_across_deltas():
    f, cs, out = SpokenFilter(), ClauseStream(), []
    for d in ["<sty", "le:cheerful> Hi there! I found it <la", "ugh> on the ", "table."]:
        out += cs.feed(f.feed(d))
    out += cs.feed(f.flush()) + cs.flush()
    text = " ".join(out)
    assert "<style:cheerful>" in text and "<laugh>" in text
    assert take_style(out[0])[0] == "cheerful"


def _said_of(reply):
    """The clauses of ``reply`` that are said, as agent_node says them, and
    the clause the StartsOver guard stopped at (None: said whole)."""
    from alfie_agent.speakable import ClauseStream, StartsOver, take_gesture, take_style
    stream, guard, said = ClauseStream(), StartsOver(), []
    clauses = []
    for i in range(0, len(reply), 5):
        clauses += stream.feed(reply[i:i + 5])
    for c in clauses + stream.flush():
        if guard.check(c):
            return said, c
        c = take_gesture(take_style(c)[1])[1]
        if c:
            said.append(c)
            guard.heard(c)
    return said, None


# Replies as the model wrote them (2026-12-17), each with the answer twice.
DRAFTED = ("<g:think>\n\nI'm looking at a room with a tall wooden bookshelf on the left side, "
           "filled with various items like containers and boxes. The floor is dark hardwood."
           "\n\n</g:think>\n\nI see a room with a tall wooden bookshelf on my left, packed "
           "with containers, boxes, and various stuff. The floor is dark hardwood throughout.")
DRAFTED_BARE_CLOSE = (
    "<g:think>\n\nI'm having trouble getting a close-up of the top shelf. Let me try "
    "turning toward it to get a better look.\n\n</g>\n\nI'm having trouble getting a "
    "close-up of the top shelf from here. Let me try turning to face it better.")
TWICE = ("<gasp>\n\nYou're holding a glass with a drink in it. Looks like you're relaxing "
         "on the couch with your laptop nearby.\n\n<point_forward>\n\nYou're holding a "
         "glass with a drink in it. Looks like you're relaxing on the couch with your "
         "laptop nearby.")


def test_the_second_copy_of_an_answer_is_where_a_reply_stops():
    said, at = _said_of(DRAFTED)
    assert said == ["I'm looking at a room with a tall wooden bookshelf on the left side, "
                    "filled with various items like containers and boxes.",
                    "The floor is dark hardwood."]
    assert at.startswith("</g:think> I see a room")
    said, at = _said_of(DRAFTED_BARE_CLOSE)
    assert len(said) == 2 and at.startswith("</g> I'm having trouble")
    said, at = _said_of(TWICE)
    assert [s for s in said if "glass" in s] == ["You're holding a glass with a drink in it."]
    assert at == "<point_forward> You're holding a glass with a drink in it."


@pytest.mark.parametrize("reply, clauses", [
    # a closing tag is no sign by itself (all as the model wrote them)
    ("Hi Alan! <g:wave></g> How are you doing today?", 2),
    ("<g:sigh>Phew, okay! I was worried there for a second. "
     "I'll stop worrying about you now.</g:sigh>", 3),
    ("<g:wink>\n</g:wink> Told you I would be! What can I help you with, Alan?", 2),
    ("<g:wave>\nHey! Not much on my end, just hanging out with the dogs.\n</g>", 2),
    # a think gesture with words, and one that wraps them and goes on to say more
    ("<g:think>\n\nOh nice, thanks Alan! Let me know if you need me to test anything.", 1),
    ("<g:think>Hmm, let me check the clock on the wall.</g:think> "
     "It is a quarter past five.", 2),
    # short answers, the like lines of a list, a sound tag
    ("No. No. Really, no.", None),
    ("The red one is on the left side of the table. "
     "The blue one is on the right side of the table.", 2),
    ("That is a good one, I have to say. <laugh> You really got me there, I admit.", 2),
])
def test_a_reply_that_does_not_start_over_is_said_whole(reply, clauses):
    said, at = _said_of(reply)
    assert at is None
    assert clauses is None or len(said) == clauses, said


@pytest.mark.parametrize("said, heard", [
    ("Looking at the picture, I can see two people.", "I can see two people."),
    ("Looking at the picture,", ""),
    ("From this image I can't tell.", "I can't tell."),
    ("The picture contains a red mug.", "I see a red mug."),
    ("The image shows a hallway.", "I see a hallway."),
    ("The image is a bit dark, so I'm not sure.", "It's a bit dark, so I'm not sure."),
    ("I see a door in the picture to my left.", "I see a door to my left."),
    # What he sees may be a picture.
    ("I see a framed picture on the wall.", None),
    ("The picture on the wall is a bit dark.", None),
    ("That picture above the desk shows a robot.", None),
    ("The man in the picture is smiling.", None),
    ("I can picture it!", None),
])
def test_he_sees_he_does_not_describe_a_picture(said, heard):
    assert as_seen(said) == (said if heard is None else heard)
