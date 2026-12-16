"""Libra voice markup: <style:...> per reply, sound tags inline (speakable.py)."""
from alfie_agent.harness import SpokenFilter
from alfie_agent.speakable import ClauseStream, strip_voice_tags, take_gesture, take_style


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
