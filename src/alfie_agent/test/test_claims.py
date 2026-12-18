"""The rules about a pair of facts (alfie_agent/claims.py): pure, no vault."""
import pytest

from alfie_agent import claims


# --- same_claim ---------------------------------------------------------------------

@pytest.mark.parametrize("a,b", [
    ("Alan likes Diet Coke.", "Alan really likes Diet Coke."),
    ("Alan likes Diet Coke a lot.", "Alan likes Diet Coke."),
    ("Danny is building a robot.", "Danny is building a robot"),
    ("The robot should be replayed.", "The robot is to be replayed."),
    ("Alan likes tea.", "Alan likes tea and cake."),
    ("Alfie is currently located in the office.", "Alfie is located in the office."),
    ("Alfie's cameras are broken.", "The cameras of Alfie are broken."),
])
def test_same_claim(a, b):
    assert claims.same_claim(a, b)


@pytest.mark.parametrize("a,b", [
    ("Alfie's cameras are broken.", "Alfie's cameras are fixed."),
    ("Danny's favorite dinosaur is a Rontosaurus.",
     "Danny's favorite dinosaur is the Brontosaurus."),
    ("The gripper is armed.", "The gripper is not armed."),
    ("Alan isn't tired.", "Alan is tired."),
    ("Alan is tired.", "Alan isn't tired."),
    ("Danny no longer likes dinosaurs.", "Danny likes dinosaurs."),
    ("Danny likes dinosaurs again.", "Danny likes dinosaurs."),
    ("Alan was in Denver.", "Alan is in Denver."),
    ("Danny has two dogs.", "Danny has dogs."),
    ("Fountains go off at 9:30 PM.", "Fountains go off at 9 PM."),
    ("Alan likes dark roast coffee beans.", "Alan likes coffee."),
    ("is the", "is the"),
    ("The user's name is Alan.", "The user's name is probably Alan."),
    ("Lisa is located in the media room.", "Lisa is likely in the media room."),
])
def test_not_same_claim(a, b):
    assert not claims.same_claim(a, b)


# A possessive changes who the sentence is about (code review, 2026-12-18): the
# shorter fact's words are all in the longer one, and it is about someone else.
SUBJECT_SHIFTS = [
    ("Alan is a pilot.", "Alan's brother is a pilot."),
    ("Danny is in second grade.", "Danny's friend Max is in second grade."),
    ("The kids are tired.", "The kids' teacher is tired."),
]
# ... and the possessives that do not: the same head on both sides, or 's for "is".
STILL_THE_SAME = [
    ("Danny's name is Danny.", "The user's name is Danny."),
    ("Alan's name is Alan, not Danny.", "Alan is the user's name, not Danny."),
    ("Alan's allergic to nuts.", "Alan is allergic to nuts."),
    ("Alan's a pilot.", "Alan is a pilot."),
]


@pytest.mark.parametrize("a,b", SUBJECT_SHIFTS)
def test_a_possessive_is_another_subject(a, b):
    assert not claims.same_claim(a, b) and not claims.same_claim(b, a)
    assert not claims.adds_nothing(a, [b]) and not claims.adds_nothing(b, [a])


@pytest.mark.parametrize("a,b", STILL_THE_SAME)
def test_a_possessive_about_the_same_thing_is_the_same_claim(a, b):
    assert claims.same_claim(a, b) and claims.same_claim(b, a)


def test_subject_heads():
    assert claims._subject_heads("Alan's brother is a pilot.") == {"brother"}
    assert claims._subject_heads("Alan\u2019s a pilot.") == {"pilot"}
    assert claims._subject_heads("The kids' teacher is Ms Lee.") == {"teacher"}
    assert claims._subject_heads("Alan's brother flies planes.") == {"brother"}
    assert claims._subject_heads("The book is Alan's.") == set()
    assert claims._subject_heads("Alan is a pilot.") == set()
    # Only the subject: a possessive in a clause after the verb is left out.
    assert claims._subject_heads(
        "Danny's name is Danny and Alfie recognizes Danny's face.") == {"name"}
    assert claims._subject_heads("Alan is the user's name, not Danny.") == set()


# Real pairs (the vault, 2026-12-18) where the longer fact adds a clause with a
# possessive: still the same claim, as before the possessive rule.
@pytest.mark.parametrize("a,b", [
    ("Alan's name is Alan.",
     "Alan is a recognized person in Alfie's environment and is known to Alfie by name."),
    ("Alan's name is Alan, not Danny.",
     "Alan is the user's name, not Danny \u2014 Alfie's face recognition initially confused "
     "him for Danny."),
    ("The user's name is Alan, not Danny.",
     "Alan is the user's name, not Danny \u2014 Alfie's face recognition initially confused "
     "him for Danny."),
    ("Danny's name is Danny.", "Danny's name is Danny and Alfie recognizes Danny's face."),
])
def test_a_possessive_after_the_verb_changes_nothing(a, b):
    assert claims.same_claim(a, b) and claims.adds_nothing(a, [b])


def test_adds_nothing():
    assert claims.adds_nothing("alan likes TEA", ["Alan likes tea."])
    assert claims.adds_nothing("Alan likes tea.", ["Alan really likes tea."])
    # One word fuller is filed: that word is often the point.
    assert not claims.adds_nothing("Alan is severely allergic to nuts.",
                                   ["Alan is allergic to nuts."])
    assert not claims.adds_nothing("Alan likes tea.", [])


def test_words_keep_a_negation():
    assert claims.words("Alan isn't tired") == {"alan", "is", "not", "tired"}
    assert claims.claim_words("Alan isn't tired") == {"alan", "not", "tired"}
    assert claims.normalized("  Alan  LIKES tea! ") == "alan likes tea"
    assert claims.normalized("?!") == ""


# --- claim_differs, shared and extra words, unattended_why ---------------------------

def test_content_words():
    assert claims.content_words("Danny", "Danny's cameras are broken.") == {"camera", "broken"}
    assert claims.shared_words("Danny", "Danny's favorite dinosaur is a Rontosaurus.",
                               "Danny's favorite dinosaur is the Brontosaurus.") == {
        "favorite", "dinosaur"}
    assert claims.extra_words("Danny", "Danny likes space, planets and black holes.",
                              "Danny likes space and holes and robots.") == {"planet", "black"}


@pytest.mark.parametrize("a,b,why", [
    ("Alan is allergic to tree nuts.", "Alan is not allergic to tree nuts.", "only one says not"),
    ("Danny is 6 years old.", "Danny is 7 years old.", "the numbers differ (6, 7)"),
    ("The user's name is Alan.", "The user's name is probably Alan.",
     "only one is hedged (probably)"),
    ("Alan likes tea.", "Alan likes tea a lot.", ""),
])
def test_claim_differs(a, b, why):
    assert claims.claim_differs(a, b) == why


@pytest.mark.parametrize("entity,reason,gone,keep,why", [
    ("Danny", "superseded", "Danny's favorite dinosaur is the Rontosaurus.",
     "Danny's favorite dinosaur is the Brontosaurus.", "superseded: a person decides"),
    ("Alan", "restated", "Alan is allergic to penicillin.", "Alan plays jazz piano.",
     "shares 0 content words with its survivor; a person decides"),
    ("Danny", "restated", "Danny likes space, planets, and black holes.",
     "Danny likes space and robots.",
     "holds 3 words its survivor lacks (black, holes, planets); a person decides"),
    ("Danny", "restated", "Danny likes space, planets and black holes.",
     "Danny likes space and holes and robots.", ""),
    # Where same_claim says the claim changes, the model's "restated" is not
    # enough: a negation, a number, a hedge (the last two from the robot's
    # real proposal file).
    ("Alan", "restated", "Alan is allergic to tree nuts.", "Alan is not allergic to tree nuts.",
     "only one says not; a person decides"),
    ("Danny", "restated", "Danny is 6 years old.", "Danny is 7 years old.",
     "the numbers differ (6, 7); a person decides"),
    ("User", "restated", "The user's name is Alan.", "The user's name is probably Alan.",
     "only one is hedged (probably); a person decides"),
    ("Lisa", "restated", "Lisa is located in the media room.",
     "Lisa is likely located in or associated with the media room.",
     "only one is hedged (likely); a person decides"),
    # A fact retired for one about someone of its subject: never unattended.
    ("Alan", "restated", "Alan is a pilot.", "Alan's brother is a pilot.",
     "shares 1 content word with its survivor; a person decides"),
    ("Danny", "restated", "Danny is in second grade.", "Danny's friend Max is in second grade.",
     "its survivor is about another subject (friend); a person decides"),
])
def test_unattended_why_from_the_texts(entity, reason, gone, keep, why):
    assert claims.unattended_why(entity, reason, gone, keep) == why


# --- which of a pair stays: one tie rule ----------------------------------------------

def test_stands_for():
    thin, full = claims.claim_words("Bob by face"), claims.claim_words("Bob by voice and face")
    other = claims.claim_words("Bob by ear")
    assert claims.stands_for(thin, full, keep_newer=False)      # says more: whatever the dates
    assert not claims.stands_for(full, thin, keep_newer=True)   # says less: never
    assert claims.stands_for(thin, other, keep_newer=True)      # neither: the newer
    assert not claims.stands_for(thin, other, keep_newer=False)
    assert claims.stands_for(thin, thin, keep_newer=True)
    assert not claims.stands_for(thin, thin, keep_newer=False)


def test_subsumed():
    assert claims.subsumed("Alfie recognizes Bob.", "Alfie recognizes Bob by face.", True)
    assert not claims.subsumed("Alfie recognizes Bob.", "Alfie recognizes Bob by face.", False)
    assert not claims.subsumed("Alfie recognizes Bob by face.", "Alfie recognizes Bob.", True)
    assert not claims.subsumed("Alan is a pilot.", "Alan's brother is a pilot.", True)
    assert not claims.subsumed("is the", "is the", True)


def test_unattended_refuses_a_subject_shift_either_way_round():
    max_ = "Danny's friend Max is in second grade."
    danny = "Danny is in second grade."
    assert "another subject" in claims.unattended_why("Danny", "restated", danny, max_)
    # The fact about Max would be lost for one about Danny.
    assert "another subject" in claims.unattended_why("Danny", "restated", max_, danny)
    # The same subject on both sides still runs.
    assert claims.unattended_why(
        "Alan", "restated", "Alan's wife likes green tea.",
        "Alan's wife likes green tea a lot.") == ""
