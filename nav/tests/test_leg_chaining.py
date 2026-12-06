#!/usr/bin/env python3
"""test_leg_chaining.py — legs chain without a stop, and never two drivers at once (2026-11-13).

    python3 nav/tests/test_leg_chaining.py   (in the rover container: imports rclpy; no robot)

run_nav2 now returns at a leg's waypoint with nav2 still driving (the next goal pre-empts it in
motion). Every other way reach moves the rover -- /cmd_vel, goal_exec's goal / turn / pass -- and
every stop() must first end that nav2 goal.
"""
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'nodes'))
import reach_node as RN  # noqa: E402


class Handle:
    def __init__(self):
        self.cancels = 0

    def cancel_goal_async(self):
        self.cancels += 1


def make():
    rclpy.init()
    node = rclpy.create_node('test_leg_chaining')
    r = object.__new__(RN.Reach)          # no subscriptions, no nav2: only what is tested
    r.spin_for = lambda s: None
    sent = []
    r.cmd = node.create_publisher(Twist, '/test/cmd_vel', 1)
    r.ge_goal = node.create_publisher(PoseStamped, '/test/ge_goal', 1)
    r.ge_turn = node.create_publisher(PoseStamped, '/test/ge_turn', 1)
    r.pub = node.create_publisher(String, '/test/ge_pass', 1)
    for name in ('cmd', 'ge_goal', 'ge_turn', 'pub'):
        pub = getattr(r, name)
        orig = pub.publish
        pub.publish = (lambda o, n: (lambda m: (sent.append((n, r.nav_gh)), o(m))))(orig, name)
        pub.publish = r._settled(pub.publish)        # as Reach.__init__ wraps them
    return r, node, sent


def test_every_other_driver_ends_a_running_nav2_goal_first():
    r, node, sent = make()
    try:
        for name, msg in (('cmd', Twist()), ('ge_goal', PoseStamped()), ('ge_turn', PoseStamped()), ('pub', String())):
            h = Handle()
            r.nav_gh = h                                 # a leg's nav2 goal still driving
            getattr(r, name).publish(msg)
            assert h.cancels == 1, f'{name}: nav2 cancelled once before it ({h.cancels})'
            assert sent[-1] == (name, None), f'{name}: published only after nav2 was ended'
        h = Handle()
        r.nav_gh = h
        r.stop()
        assert h.cancels == 1 and r.nav_gh is None, 'stop() ends nav2 too'
        r.cmd.publish(Twist())                           # nothing running: nothing cancelled
        assert h.cancels == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def legs_with_routes(lengths, dists):
    """A Reach whose house route has these lengths, one per call (before each leg, after each leg),
    and whose straight-line distance runs through dists; every leg 'reaches' its waypoint."""
    r = object.__new__(RN.Reach)
    r.stop_req = False
    said, Ls, ds = [], iter(lengths), iter(dists)
    cur = {'d': None}
    def route(g):
        return ([(0.0, 0.0)], next(Ls))
    def dist(g):
        if cur['d'] is None:
            cur['d'] = next(ds)
        return cur['d']
    def run_nav2(leg, done_within=None):
        cur['d'] = None
        return 'reached', 'waypoint within 35 cm (still driving)'
    r.house_route, r.dist, r.run_nav2 = route, dist, run_nav2
    r.leg_point = lambda g: (1.0, 0.0, 0.0)
    r.pose = (0.0, 0.0, 0.0)
    r.say = lambda **d: said.append(d)
    return r, said


def test_a_route_the_map_shut_is_a_reroute_not_no_progress():
    # 6.0 m by a shortcut through unseen space; the leg finds the wall: 7.5 m the long way; then real gains
    lengths = [6.0, 7.5, 7.5, 5.2, 5.2, 3.0, 3.0]
    r, said = legs_with_routes(lengths, [5.0, 5.5, 5.5, 4.0, 4.0, 2.5, 2.5])
    ok, why = r.legs_toward((5.0, 0.0), 1)
    assert ok, why
    assert [d['phase'] for d in said if d.get('phase') == 'reroute'] == ['reroute'], said


def test_stuck_is_still_no_progress():
    r, said = legs_with_routes([6.0, 5.9], [5.0, 4.95])
    ok, why = r.legs_toward((5.0, 0.0), 1)
    assert not ok and 'no progress' in why, why
    assert not [d for d in said if d.get('phase') == 'reroute']


def test_reroutes_are_capped():
    r, said = legs_with_routes([6.0, 7.0, 7.0, 8.0, 8.0, 9.0], [5.0] * 6)
    ok, why = r.legs_toward((5.0, 0.0), 1)
    assert not ok and 'no progress' in why, why
    assert len([d for d in said if d.get('phase') == 'reroute']) == RN.MAX_REROUTES


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print(f'ok   {name}')
    print('ALL PASS')
