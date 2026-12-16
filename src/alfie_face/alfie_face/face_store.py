"""
face_store — who is this? A gallery of SFace embeddings per person.

Each person keeps up to ``max_samples`` L2-normalized 128-d SFace embeddings,
each tagged ``manual`` (asked for: "remember my face") or ``auto`` (linked from
a recognized voice). A face matches the person with the highest similarity to
any of their samples (nearest neighbour, so different angles and lighting each
count), if that is at least ``threshold`` and ``margin`` above the next person.

Samples that nearly duplicate one already stored (similarity >= ``redundant``)
are skipped, so standing still for a while doesn't fill the gallery. Over the
cap, the oldest ``auto`` sample goes first, then the oldest ``manual`` one.

The gallery is a JSON file outside the vault (~/.alfie_face/faceprints.json,
mode 600): face embeddings are biometric data and the vault may be shared.
"""
import json
import threading
import time
from pathlib import Path

import numpy as np


def normalize(v):
    v = np.asarray(v, dtype=np.float32).reshape(-1)
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else v


def consistent(embs, min_sim=0.3):
    """Drop embeddings that don't resemble the rest (leave-one-out mean).

    With fewer than three there is no majority to compare against.
    """
    if len(embs) < 3:
        return list(embs)
    arr = np.array(embs)
    total = arr.sum(axis=0)
    return [e for e in embs if float(normalize(total - e) @ e) >= min_sim]


def clean_name(name):
    return " ".join((name or "").split())[:40]


class FaceStore:
    def __init__(self, path, *, threshold=0.42, margin=0.05, max_samples=40,
                 redundant=0.93):
        self.path = Path(path).expanduser()
        self.threshold = threshold
        self.margin = margin
        self.max_samples = max_samples
        self.redundant = redundant
        self._lock = threading.Lock()
        self._people = {}     # name -> list of {"emb", "src", "t"}
        self._load()

    # --- persistence ------------------------------------------------------------

    def _load(self):
        try:
            data = json.loads(self.path.read_text())
        except (OSError, json.JSONDecodeError):
            return
        for name, samples in data.items():
            self._people[name] = [
                {"emb": normalize(s["emb"]), "src": s.get("src", "manual"),
                 "t": float(s.get("t", 0.0))} for s in samples]

    def _save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        data = {name: [{"emb": [round(float(x), 5) for x in s["emb"]],
                        "src": s["src"], "t": round(s["t"], 1)} for s in samples]
                for name, samples in self._people.items()}
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data))
        tmp.chmod(0o600)
        tmp.replace(self.path)

    # --- queries ----------------------------------------------------------------

    def names(self):
        with self._lock:
            return sorted(self._people)

    def counts(self):
        with self._lock:
            return {k: len(v) for k, v in self._people.items()}

    def has(self, name):
        with self._lock:
            return name in self._people

    def canonical(self, name):
        """The stored spelling of ``name`` (case-insensitive), or None."""
        low = clean_name(name).lower()
        with self._lock:
            return next((k for k in self._people if k.lower() == low), None)

    def scores(self, emb):
        """``[(similarity, name)]``, best first: each person's nearest sample."""
        emb = normalize(emb)
        with self._lock:
            out = [(max(float(emb @ s["emb"]) for s in samples), name)
                   for name, samples in self._people.items() if samples]
        return sorted(out, reverse=True)

    def identify(self, emb):
        """Return ``(name or "", score)``; score is the best similarity."""
        scored = self.scores(emb)
        if not scored:
            return "", 0.0
        best, name = scored[0]
        runner = scored[1][0] if len(scored) > 1 else -1.0
        if best >= self.threshold and best - runner >= self.margin:
            return name, best
        return "", best

    def score_for(self, name, emb):
        """Similarity of ``emb`` to ``name``'s nearest sample (-1 if unknown)."""
        emb = normalize(emb)
        with self._lock:
            samples = self._people.get(name) or []
            return max((float(emb @ s["emb"]) for s in samples), default=-1.0)

    def resemblance(self, name, embs):
        """Best similarity of any of ``embs`` to ``name``'s face, -1 if unknown.

        Only ``manual`` samples count when there are any: voice-linked ones may
        be someone else's face, and must not vouch for another wrong one.
        """
        with self._lock:
            samples = self._people.get(name) or []
            manual = [s for s in samples if s["src"] == "manual"] or samples
            return max((float(normalize(e) @ s["emb"]) for e in embs for s in manual),
                       default=-1.0)

    def check_learn(self, name, embs, plausible=0.3):
        """May ``embs`` (one face, said to be ``name``) be added to ``name``?

        Returns ``(verdict, best)``: ``"new"`` (no face called ``name`` yet),
        ``"same"`` (resembles it), ``"replace"`` (it doesn't, but ``name``'s face
        was only ever guessed from a voice) or ``"differs"`` (it doesn't resemble
        a face ``name`` was taught by asking). ``plausible`` 0.3, as for voice
        links: on Alfie's gallery (2026-12-15) the same person's views taught on
        different days scored 0.56, two different people at most 0.31.
        """
        if not self.has(name):
            return "new", -1.0
        best = self.resemblance(name, embs)
        if best >= plausible:
            return "same", best
        return ("replace" if self.only_auto(name) else "differs"), best

    # --- changes ----------------------------------------------------------------

    def add(self, name, embs, src="manual"):
        """Add samples to ``name`` (created if new); returns how many were kept."""
        name = clean_name(name)
        if not name or not embs:
            return 0
        now = time.time()
        added = 0
        with self._lock:
            samples = self._people.setdefault(name, [])
            for e in embs:
                e = normalize(e)
                if any(float(e @ s["emb"]) >= self.redundant for s in samples):
                    continue
                samples.append({"emb": e, "src": src, "t": now})
                added += 1
            while len(samples) > self.max_samples:
                autos = [s for s in samples if s["src"] == "auto"]
                pool = autos if autos else samples
                oldest = min(pool, key=lambda s: s["t"])
                samples[:] = [s for s in samples if s is not oldest]
            if added:
                self._save()
        return added

    def only_auto(self, name):
        """True if all of ``name``'s samples came from voice auto-linking."""
        with self._lock:
            samples = self._people.get(name) or []
            return bool(samples) and all(s["src"] == "auto" for s in samples)

    def rename(self, old, new):
        """Move ``old``'s samples to ``new`` (merged if ``new`` exists)."""
        new = clean_name(new)
        with self._lock:
            if old not in self._people or not new or old == new:
                return False
            moved = self._people.pop(old)
            self._people.setdefault(new, []).extend(moved)
            self._save()
        return True

    def forget(self, name):
        with self._lock:
            match = [k for k in self._people if k.lower() == clean_name(name).lower()]
            if not match:
                return False, f"I don't know a face called {name}"
            del self._people[match[0]]
            self._save()
        return True, f"forgot {match[0]}'s face"
