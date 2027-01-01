#!/usr/bin/env python3
"""test_face_gallery.py — offline checks of nodes/face_gallery.py.

    python3 perception/tests/test_face_gallery.py      (no robot, no camera)

Fingerprints here are made-up 128-number vectors: a "person" is a random
direction, their looks are that direction plus a little noise.
"""
import os
import random
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "nodes"))
import face_gallery as fg  # noqa: E402

rnd = random.Random(7)


def person():
    return [rnd.gauss(0, 1) for _ in range(128)]


def look(p, noise=0.5):
    return [x + rnd.gauss(0, noise) for x in p]


def gallery():
    return fg.Gallery(os.path.join(tempfile.mkdtemp(), "faces", "gallery.json"))


def test_enroll_and_match():
    g, a, b = gallery(), person(), person()
    assert g.enroll("Amma", [look(a) for _ in range(12)])[0]
    assert g.enroll("Rakesh", [look(b) for _ in range(12)])[0]
    assert g.match(look(a))[0] == "Amma"
    assert g.match(look(b))[0] == "Rakesh"


def test_stranger_is_guest():
    g, a = gallery(), person()
    g.enroll("Amma", [look(a) for _ in range(12)])
    assert g.match(person())[0] == fg.GUEST


def test_empty_gallery_is_guest():
    assert gallery().match(person())[0] == fg.GUEST


def test_too_few_looks_refused():
    g, a = gallery(), person()
    ok, msg, _ = g.enroll("Amma", [look(a, 0.01)] * 20)      # 20 copies of one pose = 1 look
    assert not ok and "clear looks" in msg and not g.names()


def test_same_face_two_names_refused():
    g, a = gallery(), person()
    assert g.enroll("Amma", [look(a) for _ in range(12)])[0]
    ok, msg, _ = g.enroll("Mom", [look(a) for _ in range(12)])
    assert not ok and "Amma" in msg


def test_more_looks_same_person_case_insensitive():
    g, a = gallery(), person()
    _, _, n1 = g.enroll("Amma", [look(a) for _ in range(8)])
    ok, _, n2 = g.enroll("amma", [look(a) for _ in range(8)])
    assert ok and n2 > n1 and g.names() == ["Amma"]


def test_survives_restart_and_forget():
    g, a = gallery(), person()
    g.enroll("Amma", [look(a) for _ in range(12)])
    open(g.thumb_path("Amma"), "w").close()
    g2 = fg.Gallery(g.path)
    assert g2.match(look(a))[0] == "Amma"
    assert oct(os.stat(g.path).st_mode & 0o777) == "0o600"
    assert g2.forget("AMMA") and not os.path.exists(g.thumb_path("Amma"))
    assert fg.Gallery(g.path).match(look(a))[0] == fg.GUEST
    assert not g2.forget("nobody")


def test_guest_name_refused():
    assert not gallery().enroll("Guest", [look(person()) for _ in range(12)])[0]


def test_voter_needs_two_of_three():
    v = fg.NameVoter()
    assert v.update([(10.0, "Amma")], 0.0) == [None]
    assert v.update([(11.0, "Amma")], 0.5) == ["Amma"]
    assert v.update([(12.0, "guest")], 1.0) == ["Amma"]          # one odd frame does not flip it
    assert v.update([(12.0, "guest")], 1.5) == ["guest"]


def test_voter_two_people_apart():
    v = fg.NameVoter()
    for t in (0.0, 0.5):
        out = v.update([(-20.0, "Amma"), (25.0, "Rakesh")], t)
    assert out == ["Amma", "Rakesh"]


def test_voter_forgets_old_place():
    v = fg.NameVoter()
    v.update([(0.0, "Amma")], 0.0)
    v.update([(0.0, "Amma")], 0.5)
    assert v.update([(0.0, "Rakesh")], 5.0) == [None]            # 4.5 s later: starts over


if __name__ == "__main__":
    bad = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as e:          # noqa: BLE001
                bad += 1
                print(f"FAIL {name}: {e!r}")
    sys.exit(1 if bad else 0)
