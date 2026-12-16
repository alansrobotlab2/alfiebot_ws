"""Unit tests for speaker_id with a fake embedder (no model download)."""
import numpy as np

from alfie_asr.speaker_id import SpeakerID, fbank

SR = 16000


def _voice(seed, n=4):
    """A fake 'voice': a fixed direction plus a little per-utterance noise."""
    base = np.random.default_rng(seed).standard_normal(512)
    rng = np.random.default_rng(seed + 100)
    return [base + 0.3 * rng.standard_normal(512) for _ in range(n)]


def _sid(tmp_path, embs):
    it = iter(embs)
    return SpeakerID(None, tmp_path / "v.json", embed_fn=lambda a: next(it),
                     enroll_min_s=2.0)


def test_enroll_identify_and_persist(tmp_path):
    alan, bob = _voice(1), _voice(2)
    sid = _sid(tmp_path, alan[:3] + [alan[3], bob[0]])
    clip = np.zeros(SR * 1, dtype=np.float32)
    for _ in range(3):
        assert sid.identify(clip) == ("", 0.0)       # nobody enrolled yet
    assert sid.enroll("Alan")[0]
    name, score = sid.identify(clip)
    assert name == "Alan" and score > 0.8
    assert sid.identify(clip)[0] == ""                # a different voice
    reloaded = SpeakerID(None, tmp_path / "v.json", embed_fn=lambda a: alan[0])
    assert reloaded.names() == ["Alan"]
    assert (tmp_path / "v.json").stat().st_mode & 0o777 == 0o600


def test_short_audio_is_anonymous_and_not_kept(tmp_path):
    sid = _sid(tmp_path, [])
    assert sid.identify(np.zeros(SR // 2, dtype=np.float32)) == ("", 0.0)
    ok, msg = sid.enroll("Alan")
    assert not ok and "didn't hear enough" in msg


def test_enroll_learns_the_voice_that_asked(tmp_path):
    # Bob does most of the talking; Alan asks to be learned. (The majority
    # used to win: Danny's voiceprint was built from Alan's talk, 2026-12-04.)
    alan, bob = _voice(1), _voice(2)
    sid = _sid(tmp_path, alan[:1] + bob[:3] + alan[1:4] + bob[3:4])
    clip = np.zeros(SR, dtype=np.float32)
    for _ in range(5):
        sid.identify(clip)                 # alan, bob, bob, bob, alan (asks)
    ok, msg = sid.enroll("Alan")
    assert ok and "2 utterance" in msg
    assert sid.identify(clip)[0] == "Alan"
    assert sid.identify(clip)[0] == "Alan"
    assert sid.identify(clip)[0] == ""     # Bob is still nobody


def test_enroll_needs_enough_of_the_asking_voice(tmp_path):
    alan, bob = _voice(1), _voice(2)
    sid = _sid(tmp_path, bob[:3] + alan[:1])
    for _ in range(4):
        sid.identify(np.zeros(SR, dtype=np.float32))
    ok, msg = sid.enroll("Alan")           # 3 s of Bob, 1 s of Alan
    assert not ok and "I have 1.0" in msg and sid.names() == []


def test_enroll_refuses_someone_elses_voice(tmp_path):
    # "Alfie, this is Danny, learn her voice" - said by Alan.
    sid, q = _queue_sid(tmp_path)
    alan = _voice(1, 6)
    q += alan[:2]
    sid.identify(CLIP)
    sid.identify(CLIP)
    assert sid.enroll("Alan")[0]
    q += alan[2:5]
    for _ in range(3):
        sid.identify(CLIP)
    ok, msg = sid.enroll("Danny")
    assert not ok and "Alan's voice asking" in msg and sid.names() == ["Alan"]
    assert sid.enroll("alan")[0] and sid.names() == ["Alan"]    # more of Alan is fine


def test_enroll_refuses_a_voice_too_close_to_anothers(tmp_path):
    # 2026-12-15: Alan's "I'm doing fine" missed his own voiceprint, was
    # learned as Danny's, and the two prints then scored 0.89.
    sid, q = _queue_sid(tmp_path)
    alan = _voice(1, 6)
    q += alan[:2]
    sid.identify(CLIP)
    sid.identify(CLIP)
    assert sid.enroll("Alan")[0]
    sid.threshold = 0.99                   # each utterance misses Alan's print
    q += alan[2:5]
    for _ in range(3):
        sid.identify(CLIP)
    ok, msg = sid.enroll("Danny")
    assert not ok and "too much like Alan" in msg and sid.names() == ["Alan"]
    q += _voice(2, 3)                      # a different voice is fine
    for _ in range(3):
        sid.identify(CLIP)
    assert sid.enroll("Danny")[0]


def test_enroll_needs_a_fresh_request(tmp_path, monkeypatch):
    import alfie_asr.speaker_id as mod
    sid = _sid(tmp_path, _voice(1, 3))
    for _ in range(3):
        sid.identify(np.zeros(SR, dtype=np.float32))
    t = mod.time.monotonic()
    monkeypatch.setattr(mod.time, "monotonic", lambda: t + 30.0)
    ok, msg = sid.enroll("Alan")
    assert not ok and "didn't hear enough" in msg


def test_forget(tmp_path):
    sid = _sid(tmp_path, _voice(1, 3))
    for _ in range(3):
        sid.identify(np.zeros(SR, dtype=np.float32))
    sid.enroll("Alan")
    assert sid.forget("alan")[0] and sid.names() == []
    assert not sid.forget("Alan")[0]


def test_fbank_shape():
    assert fbank(np.zeros(SR, dtype=np.float32)).shape == (98, 80)
    assert fbank(np.zeros(100, dtype=np.float32)).shape == (0, 80)



def _queue_sid(tmp_path):
    """SpeakerID whose next embedding is whatever was pushed on ``q``."""
    q = []
    sid = SpeakerID(None, tmp_path / "v.json", embed_fn=lambda a: q.pop(0),
                    enroll_min_s=2.0)
    return sid, q


CLIP = np.zeros(SR, dtype=np.float32)


def test_rename_and_merge(tmp_path):
    sid, q = _queue_sid(tmp_path)
    alan, sam = _voice(1), _voice(2)
    q += alan[:2]
    sid.identify(CLIP)
    sid.identify(CLIP)
    assert sid.enroll("new voice")[0]
    ok, msg = sid.rename("New Voice", "Alan")
    assert ok and "renamed" in msg and sid.names() == ["Alan"]
    q.append(alan[2])
    assert sid.identify(CLIP)[0] == "Alan"
    q += sam[:2]
    sid.identify(CLIP)
    sid.identify(CLIP)
    sid.enroll("Sam")
    ok, msg = sid.rename("Sam", "alan")
    assert ok and "merged" in msg and sid.names() == ["Alan"]
    assert sid.counts()["Alan"] == 4
    assert not sid.rename("nobody", "X")[0]
    assert SpeakerID(None, tmp_path / "v.json", embed_fn=lambda a: 0).names() == ["Alan"]


def test_vouch_bootstraps_after_three_agreeing_utterances(tmp_path):
    sid, q = _queue_sid(tmp_path)
    sam = _voice(3, 4)
    for i in range(2):
        q.append(sam[i])
        sid.identify(CLIP)
        assert "noted" in sid.vouch("Sam", sid.last_embedding, 3.0)
    assert sid.names() == []
    q.append(sam[2])
    sid.identify(CLIP)
    assert "learned" in sid.vouch("Sam", sid.last_embedding, 3.0)
    q.append(sam[3])
    assert sid.identify(CLIP)[0] == "Sam"


def test_vouch_is_strict(tmp_path):
    sid, q = _queue_sid(tmp_path)
    alan, bob = _voice(1, 5), _voice(2)
    q += alan[:2]
    sid.identify(CLIP)
    assert sid.vouch("Alan", sid.last_embedding, 1.0) is None   # too short
    sid.identify(CLIP)
    sid.enroll("Alan")
    n = sid.counts()["Alan"]
    q.append(bob[0])                                   # someone else talking
    sid.identify(CLIP)
    assert "not linked" in sid.vouch("Alan", sid.last_embedding, 3.0)
    assert sid.counts()["Alan"] == n
    q.append(alan[2])
    sid.identify(CLIP)
    assert "+1" in sid.vouch("Alan", sid.last_embedding, 3.0)
    assert sid.counts()["Alan"] == n + 1


def test_vouch_leaves_a_voice_that_sounds_like_someone_else(tmp_path):
    sid, q = _queue_sid(tmp_path)
    alan = _voice(1, 8)
    q += alan[:2]
    sid.identify(CLIP)
    sid.identify(CLIP)
    sid.enroll("Alan")
    # Danny's face is in view, Alan talks from off camera: not Danny's voice.
    for e in alan[2:5]:
        note = sid.vouch("Danny", normalize_(e), 3.0)
        assert "resembles Alan" in note
    assert sid.names() == ["Alan"]
    # A voiceprint that has drifted toward Alan gets no more of him.
    sid._prints["Danny"] = {"emb": normalize_(alan[5] + 2.0 * _voice(4)[0]), "n": 5}
    assert "more like Alan" in sid.vouch("Danny", normalize_(alan[6]), 3.0)
    assert sid.counts()["Danny"] == 5


def normalize_(v):
    v = np.asarray(v, dtype=np.float32)
    return v / np.linalg.norm(v)
