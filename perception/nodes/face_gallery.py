"""face_gallery.py — who is who: the family's face fingerprints and the matching rules.

No ROS and no OpenCV: face_id_node.py turns a face into a 128-number fingerprint
(OpenCV's SFace) and asks this file whose it is; test_face_gallery.py runs it offline.

WHY (2027-01-01). KINO sees people (person_tracker) but not WHO they are, so
"go to mom" had to ask what she looks like. Each family member meets KINO once
("remember me, I'm Rakesh"); after that a face in view gets a name, or "guest".

Rules that keep a wrong name rarer than no name:
  - a face is someone only when its best match clears MATCH_COS AND beats the
    next person by MARGIN; otherwise it is "guest" (unknown) — a guest called
    "guest" is harmless, a guest called "Amma" is not,
  - MATCH_COS is stricter than OpenCV's suggested 0.363 for SFace: the gallery
    is small and a home has look-alike relatives,
  - enrolment keeps only samples that add something (cosine < SAME_SAMPLE to
    every sample already kept), up to MAX_SAMPLES per person, so twenty frames
    of the same pose do not crowd out the side views,
  - NameVoter: one frame never decides; a name is reported once it won
    VOTE_NEED of the last VOTE_OF looks at the same place (bearing).

Storage: one JSON file (fingerprints, never photos) + one small thumbnail per
person beside it for the screen. Both stay on the robot; forget() deletes both.
"""
import json
import math
import os
import re
import time

MATCH_COS = 0.42       # best match must reach this (OpenCV's SFace suggestion: 0.363)
MARGIN = 0.06          # ...and beat the second-best PERSON by this much
SAME_SAMPLE = 0.93     # an enrolment sample this close to a kept one adds nothing
MAX_SAMPLES = 30       # per person
MIN_SAMPLES = 6        # an enrolment with fewer good samples is refused
GUEST = "guest"


def _norm(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return [x / n for x in v]


def _cos(a, b):
    return sum(x * y for x, y in zip(a, b))


def slug(name):
    """File-safe id for a person's name ('Amma', 'Rakesh K' -> 'amma', 'rakesh_k')."""
    s = re.sub(r"[^a-z0-9]+", "_", name.strip().lower()).strip("_")
    return s or "person"


class Gallery:
    def __init__(self, path):
        self.path = path
        self.people = {}          # display name -> {"samples": [[128 floats]], "added": t}
        self.load()

    # -- storage --------------------------------------------------------------
    def load(self):
        try:
            with open(self.path) as f:
                self.people = json.load(f).get("people", {})
        except FileNotFoundError:
            self.people = {}

    def save(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"version": 1, "people": self.people}, f)
        os.chmod(tmp, 0o600)
        os.replace(tmp, self.path)

    def thumb_path(self, name):
        return os.path.join(os.path.dirname(self.path), slug(name) + ".jpg")

    # -- who ------------------------------------------------------------------
    def names(self):
        return sorted(self.people)

    def find_name(self, name):
        """The stored spelling of a name, matched without case ('amma' -> 'Amma')."""
        want = name.strip().lower()
        return next((n for n in self.people if n.lower() == want), None)

    def match(self, feature):
        """(name or GUEST, best cosine, margin over the next person)."""
        f = _norm(feature)
        scores = sorted(((max(_cos(f, s) for s in p["samples"]), n)
                         for n, p in self.people.items() if p["samples"]), reverse=True)
        if not scores:
            return GUEST, 0.0, 0.0
        best, name = scores[0]
        second = scores[1][0] if len(scores) > 1 else 0.0
        margin = best - second
        if best >= MATCH_COS and margin >= MARGIN:
            return name, best, margin
        return GUEST, best, margin

    # -- enrolment ------------------------------------------------------------
    def pick_samples(self, features, existing=()):
        """The samples worth keeping: each adds a view the others do not have."""
        kept = [_norm(s) for s in existing]
        new = []
        for feat in features:
            f = _norm(feat)
            if all(_cos(f, k) < SAME_SAMPLE for k in kept):
                kept.append(f)
                new.append(f)
            if len(kept) >= MAX_SAMPLES:
                break
        return new

    def enroll(self, name, features):
        """Add a person (or more views of them). Returns (ok, message, samples kept).

        Refused when the face already belongs to SOMEONE ELSE: two names on one
        face would make every later match a coin toss.
        """
        name = name.strip()
        if not name or slug(name) == GUEST:
            return False, "needs a name", 0
        stored = self.find_name(name) or name
        others = {n: p for n, p in self.people.items() if n != stored}
        if others:
            probe = Gallery.__new__(Gallery)
            probe.people = others
            hits = [probe.match(f)[0] for f in features]
            clash = max(set(hits) - {GUEST}, key=hits.count, default=None)
            if clash and hits.count(clash) > len(hits) // 2:
                return False, f"this face is already saved as {clash}", 0
        old = self.people.get(stored, {}).get("samples", [])
        new = self.pick_samples(features, old)
        if len(old) + len(new) < MIN_SAMPLES:
            return False, (f"only {len(old) + len(new)} clear looks (need {MIN_SAMPLES}): "
                           "face the robot in good light, about an arm's length away"), 0
        self.people[stored] = {"samples": old + new, "added": self.people.get(stored, {}).get("added", time.time())}
        self.save()
        return True, f"saved {stored}", len(old) + len(new)

    def forget(self, name):
        stored = self.find_name(name)
        if not stored:
            return False
        del self.people[stored]
        self.save()
        try:
            os.remove(self.thumb_path(stored))
        except FileNotFoundError:
            pass
        return True


VOTE_OF = 3            # looks remembered per place
VOTE_NEED = 2          # ...of which this many must agree
SAME_PLACE_DEG = 8.0   # two faces this close in bearing are the same face
FORGET_S = 2.0         # a place not seen for this long starts over


class NameVoter:
    """One frame never names anyone: a name needs VOTE_NEED of the last VOTE_OF looks."""

    def __init__(self):
        self.places = []          # [{"bearing", "t", "votes": [names]}]

    def update(self, looks, now):
        """looks: [(bearing_deg, name)] from one frame -> [stable name or None], same order."""
        self.places = [p for p in self.places if now - p["t"] <= FORGET_S]
        out = []
        for bearing, name in looks:
            place = min(self.places, key=lambda p: abs(p["bearing"] - bearing), default=None)
            if place is None or abs(place["bearing"] - bearing) > SAME_PLACE_DEG:
                place = {"bearing": bearing, "t": now, "votes": []}
                self.places.append(place)
            place.update(bearing=bearing, t=now)
            place["votes"] = (place["votes"] + [name])[-VOTE_OF:]
            best = max(set(place["votes"]), key=place["votes"].count)
            out.append(best if place["votes"].count(best) >= VOTE_NEED else None)
        return out
