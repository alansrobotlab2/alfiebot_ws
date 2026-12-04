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
    assert not ok and "seconds of speech" in msg


def test_enroll_drops_another_voice(tmp_path):
    alan, bob = _voice(1), _voice(2)
    sid = _sid(tmp_path, alan[:3] + bob[:1] + alan[3:4])
    clip = np.zeros(SR, dtype=np.float32)
    for _ in range(4):
        sid.identify(clip)
    ok, msg = sid.enroll("Alan")
    assert ok and "3 utterance" in msg
    assert sid.identify(clip)[0] == "Alan"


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
