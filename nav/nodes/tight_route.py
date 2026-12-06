"""tight_route.py — no route on the map: find turns and short drives that fit.

No ROS. reach_node.py calls plan() when nav2 says "no path"; goal_exec drives
each step and checks it again on fresh points; reach re-plans after every
step from where the rover really is. nav/tests/test_tight_route.py runs
it offline on the points measured at the door.

WHY (2026-10-10, the bedroom door, owner watching). "Go outside": the door
leaf stood open toward the rover, 30 cm ahead; the gap past its free edge was
77 cm (rover 38). nav2 said NO_VALID_PATH (208) for every goal through it,
and at footprint_padding 0.01 still only offered a 5.3 m loop: its lattice
turns on a 0.4 m radius and pays 5x for turning in place, and the rover's
left side was 5 cm from a wall corner. reach then did what it knows -- the
way back, nav2 again -- and gave up: "no path ... 3 times from the same
spot". The owner: "it can take left rotation and move". It could: this
search, on goal_exec's own checks, found forward 10 cm, left 45, forward
1.6 m in 0.4 s; driven through goal_exec step by step it went out of the
door, every step within 1.1 cm. Later, "come to me" from the far side failed
the same way after 188 s without one move toward the owner.

HOW
    A* over the rover's pose. Moves are what goal_exec does exactly: a turn
    in place (about the LEARNED pivot, so the slide is in the plan) or a
    straight drive. Each is checked with goal_exec's own turn_clear /
    drive_clear on the points -- the same test goal_exec will run before
    moving -- but at PLAN_MARGIN (2 cm), one more than goal_exec's 1 cm, so a
    plan still fits after a centimetre of slide. Points are those reach and
    goal_exec decide on (LiDAR + the fused camera map), not nav2's costmap.
    Cost: metres driven, reverse x3 (blind for low things behind), and each
    turn a fixed price plus its angle, so few, small turns win. Steered by the
    walking distance to the target around the points (_guide), not the
    straight line, so a dead end beside the goal is not searched first.

    Done = within GOAL_TOL of the target. The target is the goal when it is
    within REACH_M, else the farthest point toward it that fits (reach_node).

WHAT IT WILL NOT DO
    Plan through what it has not seen: points only exist where something
    was seen, so the search stays within SEARCH_R of the start, where the
    LiDAR (all round) and the camera (ahead) have looked. Back up more than
    BACK_MAX in one step. Take longer than BUDGET_S: then it answers None,
    and reach goes on with its other recoveries.
"""
import heapq
import math
import time

import numpy as np

from goal_exec import FRONT, MARGIN, REAR, SIDE, R, wrap

PLAN_MARGIN = 0.02            # m: goal_exec drives at 1 cm; the plan keeps 2
DRIVES = (0.05, 0.10, 0.20, 0.35, 0.50, 1.00, -0.05, -0.10)   # m, + is forward
BACK_MAX = 0.10               # m: the largest reverse (blind below the LiDAR behind)
# 5 deg turns and a 5 deg pose key (twin chairs44, 2026-11-01): the 44 cm way leaves
# 1 cm a side, so the rover must line up to ~1.5 deg. Stopped at its mouth 3.3 deg
# off, the corners let it turn right only 3 deg; with 15 deg keys the lined-up pose
# behind it counted as already seen (the start's bucket) and 22k poses found nothing.
TURNS = tuple(math.radians(a) for a in (5, 15, 30, 45, 90, -5, -15, -30, -45, -90))
TURN_COST = 0.30              # per turn, in metres of driving: a turn is ~6 s with the settle, and slides
TURN_COST_RAD = 0.15          # per radian turned
REVERSE_X = 3.0
GOAL_TOL = 0.12               # m
SEARCH_R = 2.6                # m from the start: beyond, nothing has been looked at
BUDGET_S = 3.0                # s of search, then give up (None)
MAX_EXPAND = 40000
KEY_XY, KEY_TH = 0.04, math.radians(5)
H_WEIGHT = 1.3              # >1: greedier toward the target -- any fitting way, found fast
CROP = 1.45                   # m: points beyond this from a pose cannot touch any move (1 m drive + body + margin)
MERGE_MAX = 1.5               # m: goal_exec's MAX_LEG
GUIDE = True                  # steer by the walking distance (_guide), not the straight line


def _local(pts, st):
    """Points (start frame) in the frame of pose st, cropped to CROP."""
    c, s = math.cos(st[2]), math.sin(st[2])
    q = pts - (st[0], st[1])
    b = np.stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]], 1)
    return b[(np.abs(b[:, 0]) < CROP) & (np.abs(b[:, 1]) < CROP)]


def _drive_ok(ge, p, d):
    """goal_exec.drive_clear at PLAN_MARGIN."""
    if not len(p):
        return True
    sgn = 1.0 if d >= 0 else -1.0
    x = p[:, 0] * sgn
    edge = FRONT if d >= 0 else REAR
    hit = (x > edge) & (x < edge + abs(d) + PLAN_MARGIN) & (np.abs(p[:, 1]) < SIDE + PLAN_MARGIN)
    return not hit.any()


def _turn_ok(ge, p, a):
    """goal_exec.turn_clear (learned pivot, every 3 deg) at PLAN_MARGIN."""
    return abs(a) <= _max_turn(ge, p, 1 if a > 0 else -1, abs(a)) + 1e-9


_SWEEPS = {}
_TURN_BATCH = 8               # angles (3 deg each) per step of the turn check


def _sweep(P, k, upto):
    """Rotations and slides of the body every 3 deg from 0 to upto, about P."""
    key = (round(float(P[0]), 4), round(float(P[1]), 4), k, round(upto, 4))
    if key not in _SWEEPS:
        step = math.radians(3)
        ang = np.minimum(np.arange(0.0, upto + step, step), upto) * k
        c, s = np.cos(ang), np.sin(ang)
        Rs = np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)       # A x 2 x 2
        ts = np.einsum('aij,j->ai', np.eye(2)[None] - Rs, np.asarray(P, float))  # A x 2
        _SWEEPS[key] = (np.abs(ang), Rs, ts)
    return _SWEEPS[key]


def _max_turn(ge, p, k, upto):
    """The largest turn (rad, <= upto) direction k (+1 left) the outline can
    sweep about the learned pivot, checked every 3 deg like goal_exec. One
    sweep answers every turn that way: a turn of a is clear exactly when
    every angle up to a is. All the angles in one array operation."""
    P = ge.P[k]
    m = PLAN_MARGIN + (ge.UNLEARNED_EXTRA if ge.P_n[k] < 2 else 0.0)
    # every point the outline can sweep is within its corner radius of the
    # pivot: the rest cannot touch, whatever the angle
    reach_r = math.hypot(max(FRONT, REAR) + m, SIDE + m) + 0.005
    p = p[np.hypot(p[:, 0] - P[0], p[:, 1] - P[1]) < reach_r + float(np.hypot(*P))]
    if not len(p):
        return upto
    ang, Rs, ts = _sweep(P, k, upto)
    # (p - t) @ R per angle, written out (R = [[c, -s], [s, c]]): qx = dx c + dy s,
    # qy = -dx s + dy c. In batches of angles from the start, stopping at the first
    # batch with a hit: in a tight spot the first few degrees decide, so most of the
    # sweep never needs computing. Same answer as the whole sweep at once.
    c, s = Rs[:, 0, 0], Rs[:, 1, 0]
    px, py = p[:, 0], p[:, 1]
    fx, rx, sy = FRONT + m, -REAR - m, SIDE + m
    for a0 in range(0, len(ang), _TURN_BATCH):
        a1 = min(a0 + _TURN_BATCH, len(ang))
        dx = px[None, :] - ts[a0:a1, 0, None]
        dy = py[None, :] - ts[a0:a1, 1, None]
        cc, ss = c[a0:a1, None], s[a0:a1, None]
        qx = dx * cc + dy * ss
        qy = dy * cc - dx * ss
        hit = ((qx < fx) & (qx > rx) & (np.abs(qy) < sy)).any(1)
        if hit.any():
            first = a0 + int(np.argmax(hit))
            return float(ang[first - 1]) if first > 0 else 0.0
    return upto


GUIDE_RES = 0.02              # m per cell of the walking-distance guide
GUIDE_CLEAR = 0.16            # m: the body's inner half-width (0.178) less a cell's half-diagonal


def _guide(pts, target, half=None, res=None, clear=None, extend=False, cells=None, cells_clear=None):
    """Walking distance to the target for the rover's centre, around obstacles.

    WHY (twin door49, 2026-11-01): nav2 left the rover in the pocket between the
    open door leaf and the wall. Steered by the straight line, the search filled
    that pocket first: 14-18k poses to find the way out and round, ~20 s at the
    Jetson's ~800 poses/s, so it gave up at TIGHT_BUDGET_S every time.
    Whatever its heading, the outline holds a circle of radius min(FRONT, REAR,
    SIDE) about base_link, so the centre stays that far from every point: cells
    nearer than GUIDE_CLEAR are no place for it. The walking distance over the
    rest leads the search out of dead ends. A cell it cannot reach is a pose no
    plan can pass through. Returns h(x, y) or None (then the straight line).

    cells / cells_clear: obstacles known to be drawn too THICK (the global costmap's nvblox cells,
    3-8 cm a side), kept at cells_clear instead of clear. Real robot 2026-11-15: the full 22 cm on
    top of their extra width closed a door the rover fits (rl2 quit twice; nav/tests/test_route_points.py)."""
    from scipy import ndimage
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    # half / res / clear: the learned driver's guide (reach rl_round) covers goals up to
    # RL_GOAL_M at the training env's 5 cm and clearance; the tight route keeps its own
    GUIDE_RES, GUIDE_CLEAR = (res or globals()['GUIDE_RES']), (clear or globals()['GUIDE_CLEAR'])
    half = half or SEARCH_R + 0.2
    n = int(2 * half / GUIDE_RES) + 1
    occ = np.zeros((n, n), bool)
    ij = np.floor((pts + half) / GUIDE_RES).astype(int)
    ij = ij[((ij >= 0) & (ij < n)).all(1)]
    occ[ij[:, 0], ij[:, 1]] = True
    free = ndimage.distance_transform_edt(~occ) * GUIDE_RES > GUIDE_CLEAR
    if cells is not None and len(cells):
        occ2 = np.zeros((n, n), bool)
        ij = np.floor((np.asarray(cells, float).reshape(-1, 2) + half) / GUIDE_RES).astype(int)
        ij = ij[((ij >= 0) & (ij < n)).all(1)]
        occ2[ij[:, 0], ij[:, 1]] = True
        free &= ndimage.distance_transform_edt(~occ2) * GUIDE_RES > (GUIDE_CLEAR if cells_clear is None else cells_clear)
    idx = -np.ones((n, n), int)
    idx[free] = np.arange(int(free.sum()))
    rows, cols, w = [], [], []
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = idx[max(0, -di):n - max(0, di), max(0, -dj):n - max(0, dj)]
        b = idx[max(0, di):n - max(0, -di) or None, max(0, dj):n - max(0, -dj) or None]
        ok = (a >= 0) & (b >= 0)
        rows.append(a[ok]); cols.append(b[ok])
        w.append(np.full(int(ok.sum()), GUIDE_RES * math.hypot(di, dj)))
    m = int(free.sum())
    if not m:
        return None
    g = coo_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), shape=(m, m)).tocsr()
    # every free cell within GOAL_TOL of the target is "there"
    xs = (np.arange(n) * GUIDE_RES - half + GUIDE_RES / 2)
    gx, gy = np.meshgrid(xs, xs, indexing='ij')
    src = idx[free & (np.hypot(gx - target[0], gy - target[1]) <= GOAL_TOL)]
    dist = np.full((n, n), np.inf)
    if len(src):
        dist[free] = dijkstra(g, directed=False, indices=src, min_only=True)
    elif extend:
        # The target itself is nearer than `clear` to a thing (real robot 2026-11-10, bag t = 327 s:
        # two lone camera points 12 cm from the goal; the LiDAR's nearest was 36 cm): the route
        # ends at a free cell near the target, as the start side does below -- the rover goes as
        # near as it fits and the exact finish decides the rest. Every free cell within a body
        # half-width + clear of the target may be that end, each costing its own distance to the
        # target (one extra node joined to them), so the end is the one the rover can REACH. Not
        # when the target is deep in something (no free cell that near).
        dt = np.hypot(gx - target[0], gy - target[1])
        ends = free & (dt <= SIDE + GUIDE_CLEAR)
        if not ends.any():
            return None
        e = idx[ends]
        g2 = coo_matrix((np.concatenate(w + [dt[ends]]),
                         (np.concatenate(rows + [np.full(len(e), m)]), np.concatenate(cols + [e]))), shape=(m + 1, m + 1)).tocsr()
        dist[free] = dijkstra(g2, directed=False, indices=[m], min_only=True)[:m]
    else:
        return None
    if extend:
        # rl2 (kino_sim rl2/world.py field): nearer than `clear` to a thing -- the shield lets the
        # rover get to 2 cm -- the way out to the nearest route cell + its length, not inf
        near = ~free & ~occ
        if near.any():
            dd, (ii, jj) = ndimage.distance_transform_edt(~free, return_indices=True)
            dist[near] = dist[ii[near], jj[near]] + dd[near] * GUIDE_RES

    def h(x, y):
        i, j = int((x + half) / GUIDE_RES), int((y + half) / GUIDE_RES)
        if 0 <= i < n and 0 <= j < n:
            return float(dist[i, j])
        return math.hypot(target[0] - x, target[1] - y)
    return h


def _inside_now(p):
    """Points within goal_exec's own MARGIN of the outline where the rover
    stands: goal_exec would call it touching. (Within PLAN_MARGIN is fine at
    the start: each move is checked, and a side point blocks only turns.)"""
    return ((p[:, 0] < FRONT + MARGIN) & (p[:, 0] > -REAR - MARGIN)
            & (np.abs(p[:, 1]) < SIDE + MARGIN))


def plan(pts, target, ge, budget_s=BUDGET_S):
    """pts: N x 2 obstacle points in the rover's frame (base_link, now).
    target: (x, y) in the same frame. ge: a GoalExec (for its learned pivot).
    Returns (steps, info): steps a list of ('drive', m) / ('turn', rad), merged
    and ready for goal_exec, or None; info a dict for the log."""
    t0 = time.time()
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < SEARCH_R + CROP]
    # a fused-map cell arrives as its four corners and neighbours share them:
    # one point per 5 mm is the same obstacle at a quarter of the work
    pts = np.unique(np.round(pts / 0.005), axis=0) * 0.005
    tx, ty = float(target[0]), float(target[1])
    start = (0.0, 0.0, 0.0)
    # Sorted by x once, so each pose transforms only the x-slice that can land in
    # its CROP box (a point outside +-CROP*sqrt2 in x cannot): the same points as
    # _local(pts, st), in a different order, which nothing here depends on.
    order = np.argsort(pts[:, 0], kind='stable')
    pts_sorted, xs = pts[order], pts[order, 0]
    # Every decision below looks no further than NEED from the pose: the longest
    # drive's lane (body end + drive + margin, half-width + margin) and the widest
    # turn sweep (turn_r, set below). A point beyond cannot change a drive or a turn,
    # so only the points within NEED are turned into the pose's frame.
    need = max(math.hypot(max(FRONT + max(DRIVES), REAR + BACK_MAX) + PLAN_MARGIN, SIDE + PLAN_MARGIN), 0.0) + 0.01

    def local(st):
        lo, hi = np.searchsorted(xs, (st[0] - need, st[0] + need))
        q = pts_sorted[lo:hi] - (st[0], st[1])
        q = q[q[:, 0] * q[:, 0] + q[:, 1] * q[:, 1] < need * need]
        c, s = math.cos(st[2]), math.sin(st[2])
        return np.stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]], 1)
    # A start goal_exec already calls touching (within its 1 cm) is reported,
    # not planned from: reach's escape steps off first.
    if _inside_now(_local(pts, start)).any():
        return None, {'why': 'start within 1 cm of something', 'ms': 0, 'expanded': 0}

    guide = _guide(pts, (tx, ty)) if GUIDE else None
    guide_ms = round((time.time() - t0) * 1000)

    def h(st):
        e = math.hypot(tx - st[0], ty - st[1])
        # the guide measures to the edge of the GOAL_TOL disc: never below the straight line's view of it
        return max(guide(st[0], st[1]), e - GOAL_TOL) if guide is not None else e

    def key(st):
        return (round(st[0] / KEY_XY), round(st[1] / KEY_XY), round(wrap(st[2]) / KEY_TH))

    # _max_turn keeps the points within reach_r + |P| of the pivot P; every one of
    # them is within reach_r + 2|P| of the pose, so this pre-filter drops none of them
    m_max = PLAN_MARGIN + ge.UNLEARNED_EXTRA
    turn_r = (math.hypot(max(FRONT, REAR) + m_max, SIDE + m_max) + 0.005
              + 2 * max(float(np.hypot(*ge.P[1])), float(np.hypot(*ge.P[-1]))) + 1e-6)
    need = max(need, turn_r + 0.01)
    # the slide each turn makes, in the pose's own frame: (I - R(a)) P, the same every pose
    slide = {a: (np.eye(2) - R(a)) @ ge.P[1 if a > 0 else -1] for a in TURNS}
    pq = [(h(start), 0.0, 0, start, None)]
    parent = {}
    seen = set()
    n = 0
    tie = 0
    while pq:
        if time.time() - t0 > budget_s or n > MAX_EXPAND:
            return None, {'why': 'no fit found in the time', 'ms': round((time.time() - t0) * 1000), 'expanded': n,
                          'guide_ms': guide_ms}
        _, cost, _, st, via = heapq.heappop(pq)
        k = key(st)
        if k in seen:
            continue
        seen.add(k)
        parent[k] = via
        n += 1
        if math.hypot(tx - st[0], ty - st[1]) <= GOAL_TOL:      # arrived: the straight line, not the guide
            steps = []
            while parent[k] is not None:
                pk, mv = parent[k]
                steps.append(mv)
                k = pk
            steps.reverse()
            return merge(steps), {'ms': round((time.time() - t0) * 1000), 'expanded': n, 'guide_ms': guide_ms,
                                  'end': [round(st[0], 3), round(st[1], 3), round(math.degrees(st[2]), 1)]}
        p = local(st)
        c, s = math.cos(st[2]), math.sin(st[2])
        # _drive_ok(d) for every d at once: a drive of d is clear exactly when the
        # nearest point in the body's lane (|y| < SIDE + PLAN_MARGIN) lies at least
        # d + PLAN_MARGIN beyond that end of the outline
        lane = p[np.abs(p[:, 1]) < SIDE + PLAN_MARGIN, 0] if len(p) else p[:0, 0]
        ahead = lane[lane > FRONT]
        behind = -lane[lane < -REAR]
        room_f = float(ahead.min()) - FRONT if ahead.size else math.inf
        room_b = float(behind.min()) - REAR if behind.size else math.inf
        for d in DRIVES:
            if d < -BACK_MAX:
                continue
            nst = (st[0] + d * c, st[1] + d * s, st[2])
            if math.hypot(nst[0], nst[1]) > SEARCH_R or key(nst) in seen:
                continue
            if (room_f if d >= 0 else room_b) >= abs(d) + PLAN_MARGIN:
                hn = h(nst)
                if hn == math.inf:
                    continue
                g = cost + (abs(d) if d > 0 else REVERSE_X * abs(d))
                tie += 1
                heapq.heappush(pq, (g + H_WEIGHT * hn, g, tie, nst, (k, ('drive', d))))
        pn = p[np.hypot(p[:, 0], p[:, 1]) < turn_r] if len(p) else p
        free = {k_: _max_turn(ge, pn, k_, max(abs(a) for a in TURNS)) for k_ in (1, -1)}
        for a in TURNS:
            v = slide[a]
            sl = (c * v[0] - s * v[1], s * v[0] + c * v[1])
            nst = (st[0] + sl[0], st[1] + sl[1], wrap(st[2] + a))
            if key(nst) in seen:
                continue
            if abs(a) <= free[1 if a > 0 else -1] + 1e-9:
                hn = h(nst)
                if hn == math.inf:
                    continue
                g = cost + TURN_COST + TURN_COST_RAD * abs(a)
                tie += 1
                heapq.heappush(pq, (g + H_WEIGHT * hn, g, tie, nst, (k, ('turn', a))))
    return None, {'why': 'no fit: every way is blocked', 'ms': round((time.time() - t0) * 1000), 'expanded': n}


def merge(steps):
    """Join neighbours of a kind: drives one way up to MERGE_MAX, turns one way."""
    out = []
    for kind, v in steps:
        if out and out[-1][0] == kind and (out[-1][1] > 0) == (v > 0):
            if kind == 'turn' or abs(out[-1][1] + v) <= MERGE_MAX:
                out[-1] = (kind, out[-1][1] + v)
                continue
        out.append((kind, v))
    return out


def poses_of(steps, start, ge):
    """The pose after each step, from start (x, y, th): what the plan expects,
    turns sliding about the learned pivot as goal_exec's do. For drawing."""
    x, y, th = start
    out = [(x, y, th)]
    for kind, v in steps or []:
        if kind == 'drive':
            x, y = x + v * math.cos(th), y + v * math.sin(th)
        else:
            sl = R(th) @ ((np.eye(2) - R(v)) @ ge.P[1 if v > 0 else -1])
            x, y, th = x + float(sl[0]), y + float(sl[1]), wrap(th + v)
        out.append((x, y, th))
    return out


def describe(steps):
    """[('drive', 0.1), ('turn', 0.785)] -> 'F10 L45' (for the log and the brain)."""
    words = []
    for kind, v in steps or []:
        if kind == 'drive':
            words.append(f"{'F' if v > 0 else 'B'}{abs(v) * 100:.0f}")
        else:
            words.append(f"{'L' if v > 0 else 'R'}{abs(math.degrees(v)):.0f}")
    return ' '.join(words)


# ── what the camera says, checked before it is believed ─────────────────────
# Real robot 2026-10-20 (reach log 14:53-16:11): when the plan on ALL points
# failed, a plan on the LiDAR alone was driven -- and goal_exec, which checks
# every move on ALL points, refused its first move 7 times in 15 ("obstacle
# 0.20 m into the 0.35 m leg": a chair's splayed foot, a table edge, under or
# over the LiDAR's plane). Twice the very same plan was made again from the
# same spot and refused again ("F40 L30 F135 L30 F20", 16:06:48 and :57),
# then the goal went on to wander (way_back, 24-32 hops).
# The LiDAR plan exists for one reason: the camera map holds glossy-floor
# specks that go away when seen from another angle (the door gap, 2026-10-10).
# So a camera point in a LiDAR plan's way is a SUSPECT, and the rover finds
# out which it is instead of driving into a refusal:
#   - the moves before the first blocked one are driven (clear on every
#     point): that is a new viewpoint;
#   - a suspect still there when seen from another pose (>= VIEW_M moved or
#     VIEW_DEG turned, measured by the odometry) is CONFIRMED: real, kept for
#     the whole goal and planned around on every point set;
#   - one the camera cannot see from here (beside, behind, too near for its
#     view of the floor) blocks plans UNTIL THE NEXT MOVE (goal_exec refuses on
#     it anyway), then it is re-read from the fresh map -- never believed for
#     the goal: twin chairs44 2026-10-20, a passing glitch by the bumper became
#     a wall for the whole goal that way, and the goal took 144-182 s, not 30;
#   - a refused move makes the camera points it was refused on suspects.
# A confirmed point stays in the plan, so no refused plan repeats.
CAM_HALF_FOV = math.radians(40)    # the D555 IR is 90 deg; 5 deg kept off its edges
CAM_NEAR, CAM_FAR = 0.35, 3.0      # m from base_link: nearer, the floor is under its view
VIEW_M, VIEW_DEG = 0.05, 10.0
SAME_POINT_M = 0.04


def to_base(w, pose):
    """odom points -> base_link at pose (x, y, th)."""
    w = np.asarray(w, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    q = w - (pose[0], pose[1])
    return np.stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]], 1)


def to_odom(b, pose):
    """base_link points at pose -> odom."""
    b = np.asarray(b, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * b[:, 0] - s * b[:, 1], pose[1] + s * b[:, 0] + c * b[:, 1]], 1)


def in_view(b):
    """base_link points the camera sees from here (mask)."""
    b = np.asarray(b, float).reshape(-1, 2)
    r = np.hypot(b[:, 0], b[:, 1])
    return (np.abs(np.arctan2(b[:, 1], b[:, 0])) < CAM_HALF_FOV) & (r > CAM_NEAR) & (r < CAM_FAR)


def move_hits(ge, p, kind, v, m=MARGIN):
    """Mask of the points p (base_link before the move) goal_exec would refuse
    the move on: its own drive_clear / turn_clear tests, at its own margin."""
    p = np.asarray(p, float).reshape(-1, 2)
    if not len(p):
        return np.zeros(0, bool)
    if kind == 'drive':
        sgn = 1.0 if v >= 0 else -1.0
        x = p[:, 0] * sgn
        edge = FRONT if v >= 0 else REAR
        return (x > edge) & (x < edge + abs(v) + m) & (np.abs(p[:, 1]) < SIDE + m)
    k = 1 if v > 0 else -1
    P = ge.P[k]
    mm = m + (ge.UNLEARNED_EXTRA if ge.P_n[k] < 2 else 0.0)
    hit = np.zeros(len(p), bool)
    for s in np.linspace(0.0, v, max(2, int(abs(math.degrees(v)) / 3) + 1)):
        q = (p - (np.eye(2) - R(s)) @ P) @ R(s)
        hit |= (q[:, 0] < FRONT + mm) & (q[:, 0] > -REAR - mm) & (np.abs(q[:, 1]) < SIDE + mm)
    return hit


def first_blocked(steps, pts, ge):
    """The first move of a plan (from the rover, base_link) goal_exec would
    refuse on pts: (index, those points in base_link), or (None, empty)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if not len(pts) or not steps:
        return None, pts[:0]
    for i, (st, (kind, v)) in enumerate(zip(poses_of(steps, (0.0, 0.0, 0.0), ge), steps)):
        hit = move_hits(ge, to_base(pts, st), kind, v)
        if hit.any():
            return i, pts[hit]
    return None, pts[:0]


class Evidence:
    """Camera points met in a LiDAR plan's way, for one goal, in odom:
    suspects (with the pose each was seen from) and confirmed points."""

    def __init__(self):
        self.confirmed = np.zeros((0, 2))
        self.unseen = np.zeros((0, 2))         # blockers out of view: until the next move
        self.sus = np.zeros((0, 2))
        self.sus_pose = np.zeros((0, 3))

    def base(self, pose):
        """The points plans must avoid (confirmed + this spot's unseen), base_link at pose."""
        w = np.vstack([self.confirmed, self.unseen])
        return to_base(w, pose) if len(w) else w

    def veto(self, b, pose):
        """Avoid these base_link points until the rover next moves."""
        b = np.asarray(b, float).reshape(-1, 2)
        if len(b):
            self.unseen = np.vstack([self.unseen, to_odom(b, pose)])

    def moved(self):
        """The rover moved: what it could not see is re-read from the fresh map."""
        self.unseen = np.zeros((0, 2))

    def confirm(self, b, pose):
        """Believe these base_link points (seen at pose) from now on."""
        b = np.asarray(b, float).reshape(-1, 2)
        if len(b):
            w = np.unique(np.round(to_odom(b, pose) / 0.01), axis=0) * 0.01
            self.confirmed = np.unique(np.round(np.vstack([self.confirmed, w]) / 0.01), axis=0) * 0.01
        return len(b)

    def check(self, b, pose):
        """Blockers b (base_link at pose): confirm what is out of the camera's
        view or was a suspect seen from another pose; keep the rest as
        suspects seen from here. Returns (confirmed now, still unverified)."""
        b = np.asarray(b, float).reshape(-1, 2)
        if not len(b):
            return 0, 0
        w = to_odom(b, pose)
        sure = ~in_view(b)
        if len(self.sus):
            d = np.hypot(w[:, None, 0] - self.sus[None, :, 0], w[:, None, 1] - self.sus[None, :, 1])
            moved = np.hypot(self.sus_pose[:, 0] - pose[0], self.sus_pose[:, 1] - pose[1])
            turned = np.degrees(np.abs((self.sus_pose[:, 2] - pose[2] + math.pi) % (2 * math.pi) - math.pi))
            other_view = (moved >= VIEW_M) | (turned >= VIEW_DEG)
            sure |= ((d < SAME_POINT_M) & other_view[None, :]).any(1)
            known_here = ((d < SAME_POINT_M) & ~other_view[None, :]).any(1)
        else:
            known_here = np.zeros(len(b), bool)
        out = ~in_view(b) & sure
        self.confirm(b[sure & ~out], pose)       # seen from two poses: real
        self.veto(b[out], pose)                  # cannot see it from here: avoid it, for now
        new = ~sure & ~known_here
        if new.any():
            self.sus = np.vstack([self.sus, w[new]])
            self.sus_pose = np.vstack([self.sus_pose, np.tile(np.asarray(pose[:3], float), (int(new.sum()), 1))])
        return int(sure.sum()), int((~sure).sum())

    def look_turn(self, b, pts, ge):
        """A small turn that keeps the blockers b in view and is clear on pts
        (both base_link): a second viewpoint without driving. None if none."""
        b = np.asarray(b, float).reshape(-1, 2)
        bearing = math.atan2(float(np.mean(b[:, 1])), float(np.mean(b[:, 0])))
        cands = sorted((math.radians(a) for a in (15, -15, 30, -30)),
                       key=lambda a: abs(bearing - a))
        for a in cands:
            if abs(bearing - a) < CAM_HALF_FOV and not move_hits(ge, pts, 'turn', a).any():
                return a
        return None
