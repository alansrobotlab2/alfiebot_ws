"""Libra voice markup: <style:...> per reply, sound tags inline (speakable.py)."""
from alfie_agent.harness import SpokenFilter
from alfie_agent.speakable import ClauseStream, strip_voice_tags, take_style


def test_take_style_reads_and_removes_the_marker():
    assert take_style("<style:excited> We found the can!") == ("excited", "We found the can!")
    assert take_style("<style: calm slow>Okay.") == ("calm slow", "Okay.")
    assert take_style("<Style=Whispering> shh") == ("whispering", "shh")
    assert take_style("No marker here.") == (None, "No marker here.")
    assert take_style("<style:sad>") == ("sad", "")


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
