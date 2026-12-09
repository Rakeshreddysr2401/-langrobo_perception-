#!/usr/bin/env python3
"""test_arrow_back.py — an arrow pointing back along the travel: nav2 gets the spot facing the travel.

    python3 nav/tests/test_arrow_back.py   (in the rover container: imports rclpy; no robot)

Real robot 2026-12-09 goal 3: the arrow 145 deg off the travel, nav2 planned past the goal and
reversed into it, MPPI dithered 20 s. Reach.nav2_goal hands nav2 (x, y, bearing) when the arrow is
more than ARROW_BACK_DEG off the bearing from the rover; the finish turns to the arrow.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'nodes'))
import reach_node as RN  # noqa: E402


class Stub:
    def __init__(self, pose):
        self.pose, self.said = pose, []

    def dist(self, g):
        return math.hypot(g[0] - self.pose[0], g[1] - self.pose[1])

    def say(self, **kw):
        self.said.append(kw)


def ng(pose, g):
    s = Stub(pose)
    return RN.Reach.nav2_goal(s, g), s.said


bad = []
# the real goal 3: rover at (-0.40, 0.35), goal (0.691, 0.656, -115.7 deg)
g = (0.691, 0.656, math.radians(-115.7))
out, said = ng((-0.40, 0.35, math.radians(-149.3)), g)
b = math.atan2(g[1] - 0.35, g[0] + 0.40)
if not (out[:2] == g[:2] and abs(out[2] - b) < 1e-9 and said and said[0]['phase'] == 'arrow_back'):
    bad.append(f'real goal 3: {out} {said}')
# arrow along the travel, and 80 deg off: unchanged, nothing said
for deg in (0.0, 80.0, -80.0):
    g2 = (1.0, 0.0, math.radians(deg))
    out, said = ng((0.0, 0.0, 0.0), g2)
    if out != g2 or said:
        bad.append(f'arrow {deg} deg off: changed to {out}')
# arrow straight back, but already at the spot (within FINISH_NEAR): unchanged (the finish turns)
g3 = (0.05, 0.0, math.pi)
out, said = ng((0.0, 0.0, 0.0), g3)
if out != g3:
    bad.append(f'at the spot: changed to {out}')
# no pose yet: unchanged
s = Stub(None)
if RN.Reach.nav2_goal(s, g) != g:
    bad.append('no pose: changed')
for x in bad:
    print('  !', x)
print('PASS' if not bad else 'FAIL')
sys.exit(1 if bad else 0)
