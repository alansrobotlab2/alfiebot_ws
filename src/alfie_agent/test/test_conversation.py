"""Conversation words: backchannels, closers, stoppers, transcript wake, echo."""
from alfie_agent import conversation as c


def test_backchannels_are_not_turns():
    for t in ("Yeah.", "Okay.", "Mm.", "Yeah, that's great.", "Good, Alfie.",
              "okay cool"):
        assert c.is_backchannel(t), t


def test_requests_and_questions_are_not_backchannels():
    for t in ("Yeah, check the other one.", "Is that right?", "Okay, pick up the can.",
              "What time is it?"):
        assert not c.is_backchannel(t), t


def test_after_a_question_yeah_is_the_answer():
    assert not c.is_backchannel("Yeah.", after_question=True)
    assert not c.is_backchannel("Sounds good.", after_question=True)
    assert c.is_backchannel("Mm.", after_question=True)


def test_closers_and_stoppers():
    assert c.is_closer("That's all, thanks.")
    assert c.is_closer("Thanks, Alfie.")
    assert c.is_closer("Okay, never mind, Alfie.")
    assert not c.is_closer("Stop the music.")   # a request
    assert c.is_stopper("Alfie, stop.")
    assert c.is_stopper("Hold on.")
    assert not c.is_stopper("Stop the music.")


def test_end_words_by_kind():
    for text, kind in (
            ("Thanks.", "thanks"), ("Thank you!", "thanks"),
            ("Okay cool, thanks Alfie.", "thanks"), ("Good, Alfie. Thank you.", "thanks"),
            ("That's fine for now, thank you.", "thanks"),
            ("That's all, thanks.", "thanks"),          # the last closer names it
            ("Goodbye.", "bye"), ("Okay, bye bye.", "bye"), ("See you later, Alfie.", "bye"),
            ("Good night.", "night"),
            ("No, thank you.", "done"), ("I'm good.", "done"), ("That's it.", "done"),
            ("Stop.", "quiet"), ("Never mind.", "quiet"),
            ("Not you.", "dismiss"), ("Go away.", "dismiss")):
        assert c.closer_kind(text) == kind, text
        assert c.is_closer(text), text


def test_talk_about_thanks_or_goodbye_is_not_an_end_word():
    for text in ("Say thank you to Danny.", "Tell him goodbye for me.",
                 "Thanks for the weather, what about tomorrow?", "Is that all?",
                 "That's it?", "Good boy.", "Pretty good.", "Yes please.", "No.",
                 "Okay.", "Stop the music.", "I was talking to you about the can."):
        assert c.closer_kind(text) == "", text


def test_dismissal_counts_anywhere_in_the_utterance():
    for text in ("Sorry Alfie, I wasn't talking to you.",
                 "We're not talking to you right now, buddy.",
                 "Nobody asked you.", "Alfie, mind your own business.",
                 "Oh, stay out of it, would you?"):
        assert c.closer_kind(text) == "dismiss", text


def test_after_a_question_thanks_behind_an_answer_is_the_answer():
    # "Want me to save it?" -> "Yes, thank you" / "Okay, thanks" say yes.
    for text in ("Yes, thank you.", "Okay, thanks.", "Sure, thanks Alfie.", "Great, thanks."):
        assert c.closer_kind(text, after_question=True) == "", text
        assert not c.is_backchannel(text, after_question=True), text   # so: a turn
        assert c.closer_kind(text) == "thanks", text
    # A bare thanks, a goodbye or a decline still ends it.
    assert c.closer_kind("Thank you.", after_question=True) == "thanks"
    assert c.closer_kind("Okay, bye.", after_question=True) == "bye"
    assert c.closer_kind("No thanks.", after_question=True) == "done"


def test_sign_offs():
    first = lambda lines: lines[0]   # noqa: E731
    assert c.sign_off("thanks", pick=first) == "You're welcome."
    assert c.sign_off("bye", pick=first) == "Bye!"
    assert c.sign_off("night", pick=first) == "Good night."
    assert c.sign_off("done", pick=first) == "Okay."
    # Told to be quiet, or that the talk was not his: say nothing.
    assert c.sign_off("quiet") == "" and c.sign_off("dismiss") == "" and c.sign_off("") == ""
    # A sign-off must not itself read as an end word that needs another one.
    for kind, lines in c.SIGN_OFFS.items():
        for line in lines:
            assert c.sign_off(c.closer_kind(line)) == "" or c.is_echo(line, line), line


def test_a_reply_that_says_he_is_lost():
    for text in ("Flip what? Happy to help, but I need a little more to go on.",
                 "I'm not sure what you mean by \"flip\" or \"workers.\" "
                 "Could you say a bit more?",
                 "I'm not quite following, sorry.", "They were absolutely what?",
                 "I don't know who \"he\" is.", "Could you clarify what you mean?",
                 "I’m not sure what you’re referring to.", "Were you talking to me?",
                 "have what? I think I missed the rest of your sentence."):
        assert c.is_lost_reply(text), text
    for text in ("It's half past five.", "Sure, what would you like to know?",
                 "I'm not sure what time the store closes.", "Guess what? I found it.",
                 "I don't know what the weather is like in Paris.",
                 "Nice! Do you have a favorite planet?", "I'm not sure who they are."):
        assert not c.is_lost_reply(text), text


def test_transcript_wake():
    assert c.split_wake("Hey Alfie, what time is it?") == "what time is it?"
    assert c.split_wake("Alfie.") == ""
    assert c.split_wake("Um, Alfie, dance!") == "dance!"
    assert c.split_wake("Hey Alfy what's up") == "what's up"   # ASR spelling
    assert c.split_wake("So I told Alfie about it") is None
    assert c.split_wake("Uh um Alfie hello") is None          # two fillers
    assert c.split_wake("What time is it?") is None


def test_a_mention_is_not_an_address():
    assert c.mentions_name_midsentence("Did Alfie finish the report?")
    assert c.mentions_name_midsentence("I told Alfie already.")
    assert c.mentions_name_midsentence("Alfie's battery is low.")
    assert not c.mentions_name_midsentence("Alfie, what time is it?")
    assert not c.mentions_name_midsentence("What time is it, Alfie?")
    assert not c.mentions_name_midsentence("What time is it?")


def test_echo_overlap():
    said = "The red can is on the kitchen table next to the window."
    assert c.echo_overlap("the kitchen table next to the window", said) == 1.0
    assert c.echo_overlap("no wait pick up the blue one", said) < 0.6


def test_echo_needs_a_contiguous_fragment_of_the_reply():
    said = ("Once upon a time, a small robot named Alfie lived in a workshop. "
            "It is half past five.")
    assert c.is_echo("a small robot named Alfie lived", said)
    assert c.is_echo("half past five", said)
    # The user reusing scattered words of the reply is not echo.
    assert not c.is_echo("actually what time is it", said)
    assert not c.is_echo("what time is it", said)
    # Stop and wake words never are.
    assert not c.is_echo("stop", "I will not stop now.")
    assert not c.is_echo("Alfie, stop.", "Alfie, stop.")
    assert not c.is_echo("Alfie.", "My name is Alfie.")
    assert not c.is_echo("Not you.", "No, not you.")
    # The polite end words can be: he says them himself.
    assert c.is_echo("Thanks.", "Thanks for the correction, Danny!")
    assert c.is_echo("Bye.", "Bye!")
    assert not c.is_echo("Thanks.", "It is half past five.")
    # Echo of a reply that names him still counts.
    assert c.is_echo("Alfie lived in a workshop full of tools", said + " full of tools")


def test_question_detection():
    assert c.ends_with_question("Want me to grab it?")
    assert c.ends_with_question('He said "really?"')
    assert not c.ends_with_question("I grabbed it.")


def test_is_motion_stop_is_looser_than_stopper():
    from alfie_agent import conversation as convo
    for text in ("stop", "Alfie stop that", "whoa, stop stop!", "freeze",
                 "let go of it", "abort"):
        assert convo.is_motion_stop(text), text
    for text in ("pick up the can", "what's the weather", "go on"):
        assert not convo.is_motion_stop(text), text
