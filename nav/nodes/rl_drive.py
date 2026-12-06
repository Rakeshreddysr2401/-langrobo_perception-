"""rl_drive.py -- the learned tight-space driver: observation, policy, shield. No ROS.

RL_PLAN.md. reach_node.rl_round() calls step() at 10 Hz with what it already
has (obstacle points in base_link from near_now(): LiDAR + fused camera +
sonar; the target; the walking-distance guide; odometry) and publishes the
command it returns on /cmd_vel. Trained in ~/kino_sim/rl (env.py): the
observation, the action scaling and the SHIELD here must stay identical to
env.py -- kino_sim rl/tests check it on random cases.

THE SHIELD decides, not the policy: every command is rolled 0.8 s ahead with
the measured motion model (lag, deadband, the learned pivot slide) and sent
only if the outline + 2 cm (SHIELD_MARGIN) meets no point on the way. Else
the same turn at half speed, else the turn alone, else stop. The policy can be
clumsy; it cannot drive into what the rover sees.
"""
import json
import math

import numpy as np

FRONT, REAR, SIDE = 0.182, 0.178, 0.19          # = goal_exec
SECTORS, CLIP = 72, 3.0
VX_MAX, VX_MIN, WZ_MAX = 0.20, -0.10, 1.5
OBS_DIM = SECTORS + 3 + 3 + 2 + 2 + 5 + 1
MAX_S = 60.0
SHIELD_T, SHIELD_DT, SHIELD_MARGIN = 16, 0.05, 0.02    # 0.8 s in 0.05 s steps (0.1: a hard turn moved the rear corner ~4 cm between checks -- kino_sim rl2 r008, 2026-11-10)
HALF_TRACK, DEADBAND, TURN_GAIN, TURN_OFF, ARC = 0.17, 0.01, 0.52, 0.21, 0.22
LAG_S = 0.2
SHIELD_NEAR_M = 1.6                              # points farther cannot be met in 0.8 s


class Policy:
    """The exported actor (kino_sim rl/export.py): normaliser + MLP with ELU, numpy."""

    def __init__(self, path):
        d = np.load(path)
        self.mean = d['mean'] if 'mean' in d else None
        self.std = d['std'] if 'std' in d else None
        self.eps = float(d['eps']) if 'eps' in d else 0.0
        self.n = int(d['n_layers'])
        self.W = [d[f'W{i}'] for i in range(self.n)]
        self.b = [d[f'b{i}'] for i in range(self.n)]
        self.meta = json.loads(str(d['meta'])) if 'meta' in d else {}
        assert int(d['obs_dim']) == OBS_DIM, f"policy expects {int(d['obs_dim'])} inputs, rl_drive builds {OBS_DIM}"

    def __call__(self, obs):
        x = np.asarray(obs, np.float32)
        if self.mean is not None:
            x = (x - self.mean) / (self.std + self.eps)
        for i in range(self.n):
            x = x @ self.W[i].T + self.b[i]
            if i < self.n - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return x


def to_cmd(a):
    a = np.clip(np.asarray(a, float), -1, 1)
    vx = a[0] * VX_MAX if a[0] >= 0 else -a[0] * VX_MIN
    return float(vx), float(a[1] * WZ_MAX)


def outline_dist(bx, by, margin=0.0):
    dx = np.maximum(bx - (FRONT + margin), -(REAR + margin) - bx)
    dy = np.abs(by) - (SIDE + margin)
    out = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
    return np.where((dx < 0) & (dy < 0), np.minimum(np.maximum(dx, dy), 0), out)


def sectors(pts):
    """72 x clearance from the outline per 5 deg sector, base_link points (m, clipped)."""
    S = np.full(SECTORS, CLIP)
    if pts is None or not len(pts):
        return S
    bx, by = pts[:, 0], pts[:, 1]
    d = np.minimum(outline_dist(bx, by), CLIP)
    sec = np.clip(((np.arctan2(by, bx) + math.pi) / (2 * math.pi) * SECTORS).astype(int), 0, SECTORS - 1)
    np.minimum.at(S, sec, d)
    return S


def guide_obs(h, x, y, th, goal_b):
    """(walking distance, sin, cos of its downhill in the body frame) at (x, y, th) in the
    guide's frame; h(x, y) -> m or inf (tight_route._guide). Straight line when no guide."""
    gd = math.hypot(*goal_b)
    ga = math.atan2(goal_b[1], goal_b[0])
    if h is None:
        return min(gd, CLIP), math.sin(ga), math.cos(ga)
    F0 = h(x, y)
    best, bestF = None, F0
    for k in range(8):
        a = k * math.pi / 4
        f = h(x + 0.15 * math.cos(a), y + 0.15 * math.sin(a))
        if f < bestF:
            best, bestF = a, f
    if best is None or not math.isfinite(F0) or F0 > 500:
        return min(gd, CLIP), math.sin(ga), math.cos(ga)
    da = best - th
    return min(F0, CLIP), math.sin(da), math.cos(da)


def observe(pts, goal_b, guide, vel, last, pack, t):
    """The OBS_DIM vector, exactly as env.py builds it.
    pts: N x 2 base_link; goal_b: (x, y) base_link; guide: (F, sin, cos) from guide_obs;
    vel: measured (vx, wz); last: last SENT (vx, wz) in m/s, rad/s;
    pack: (pl (x, y), pr (x, y), k); t: s in RL mode."""
    S = sectors(pts)
    gd = math.hypot(*goal_b)
    ga = math.atan2(goal_b[1], goal_b[0])
    pl, pr, k = pack
    return np.concatenate([S / CLIP,
                           [min(gd, CLIP) / CLIP, math.sin(ga), math.cos(ga)],
                           [guide[0] / CLIP, guide[1], guide[2]],
                           [vel[0] / 0.2, vel[1] / 1.0],
                           [last[0] / VX_MAX, last[1] / WZ_MAX],
                           [pl[0] / 0.1, pl[1] / 0.1, pr[0] / 0.1, pr[1] / 0.1, k],
                           [min(t, MAX_S) / MAX_S]]).astype(np.float32)


def _targets(vx, wz, k):
    vl, vr = vx - wz * HALF_TRACK, vx + wz * HALF_TRACK
    if abs(vl) < DEADBAND and abs(vr) < DEADBAND:
        return 0.0, 0.0
    if abs(vx) > 0.02:
        return vx, ARC * wz
    return vx, math.copysign(max(0.0, k * (TURN_GAIN * abs(wz) - TURN_OFF)), wz)


# HOW THE ROVER REALLY TURNS WHILE DRIVING (measured 2026-11-15, ./rover response arc + arc2, 38 rows,
# logs/calib/response_20261115-02*.json; kino_sim rl2/env.py real_targets is this, in torch).
# _targets above ("22 % of a turn command, forward speed unchanged") holds only for gentle turns:
# the share followed is 0.14-0.19 up to 0.5 rad/s and 0.29-0.45 at 0.8-1.5, building over 0.4-0.9 s;
# the forward speed halves once the inner side is driven backwards (q = |wz| x 0.17 / |vx| > 1.3);
# on the spot the old formula fits, right turns 13-58 % faster than left.
# The shield cannot know which rover it is today (battery, floor): for rl2 a command is safe only if it
# is safe for EVERY model here -- (share x, turn lag s, forward kept in a hard turn, right/left spot):
#   least turn, full forward | most turn, full forward | most turn, least forward
MEASURED = ((0.8, 0.9, 1.0, 0.85), (1.2, 0.4, 1.0, 1.35), (1.2, 0.4, 0.45, 1.35))


def turn_share(a):
    """Share of a turn command |wz| = a followed while driving, steady state (the measured curve)."""
    return 0.13 + 0.06 * min(max(a / 0.5, 0.0), 1.0) + 0.19 * min(max((a - 0.5) / 0.3, 0.0), 1.0)


def _targets_real(vx, wz, k, share_k, f_min, asym):
    """-> (v target, w target, driving) for one MEASURED model."""
    vt, wt = _targets(vx, wz, k)
    if abs(vt) <= 1e-6:
        return vt, (wt * asym if wz < 0 else wt), False
    a = abs(wz)
    q = a * HALF_TRACK / max(abs(vx), 1e-3)
    f = 1.0 - (1.0 - f_min) * min(max((q - 0.9) / 0.4, 0.0), 1.0)
    return vt * f, turn_share(a) * share_k * wz, True

_m = SHIELD_MARGIN
_ru = np.arange(-REAR - _m, FRONT + _m + 1e-6, 0.02)
_rv = np.arange(-SIDE - _m, SIDE + _m + 1e-6, 0.02)
RING_U = np.concatenate([_ru, _ru, np.full_like(_rv, -REAR - _m), np.full_like(_rv, FRONT + _m)])
RING_V = np.concatenate([np.full_like(_ru, -SIDE - _m), np.full_like(_ru, SIDE + _m), _rv, _rv])
CREEP_TOL = 0.001             # m: how much nearer an already-close point may come (rounding)


def sweep_hits(pts, vx, wz, vel, pack, lag=LAG_S, known=None, model=None):
    """Does command (vx, wz), held 0.8 s from the measured (v, w), bring the outline + 2 cm
    onto any base_link point? model: one of MEASURED, or None for the old single model."""
    back = known is not None and vx < 0
    if (pts is None or not len(pts)) and not back:
        return False
    if pts is None:
        pts = np.zeros((0, 2))
    pl, pr, k = pack
    a = aw = SHIELD_DT / (lag + SHIELD_DT)
    if model is None:
        vt, wt = _targets(vx, wz, k)
    else:
        share_k, lag_w, f_min, asym = model
        vt, wt, driving = _targets_real(vx, wz, k, share_k, f_min, asym)
        if driving:
            aw = SHIELD_DT / (lag_w + SHIELD_DT)
    v, w = vel
    x = y = th = 0.0
    m = SHIELD_MARGIN
    # a point ALREADY within the margin (crept in: raster cells, noise) blocks only motion that
    # brings the outline nearer to it; else every command, backing away too, is refused and the
    # rover is pinned (rl2 r002, 2026-11-09: 1 in 3 stalls ended 0-0.2 cm from a thing, frozen)
    d0 = outline_dist(pts[:, 0], pts[:, 1])
    near0 = ((pts[:, 0] < FRONT + m) & (pts[:, 0] > -REAR - m) & (np.abs(pts[:, 1]) < SIDE + m))
    for _ in range(SHIELD_T):
        v += a * (vt - v)
        w += aw * (wt - w)
        P = pl if w >= 0 else pr
        vb, vyb = v + w * P[1], -w * P[0]
        c, s = math.cos(th), math.sin(th)
        x, y, th = x + (vb * c - vyb * s) * SHIELD_DT, y + (vb * s + vyb * c) * SHIELD_DT, th + w * SHIELD_DT
        c, s = math.cos(th), math.sin(th)
        qx, qy = pts[:, 0] - x, pts[:, 1] - y
        bx, by = c * qx + s * qy, -s * qx + c * qy
        inb = (bx < FRONT + m) & (bx > -REAR - m) & (np.abs(by) < SIDE + m)
        if inb.any():
            inb &= ~(near0 & (outline_dist(bx, by) >= d0 - CREEP_TOL))
            if inb.any():
                return True
        if back:
            # backing up: the outline + margin must stay over KNOWN floor (known_floor.py: seen by
            # the camera or driven over) -- nothing on the rover looks back (rl2 r003, 2026-11-09)
            ru, rv = RING_U, RING_V
            if not known(x + c * ru - s * rv, y + s * ru + c * rv).all():
                return True
    return False


# The shield's alternatives, as (speed factor, turn factor) of the asked command. Until 2026-11-13
# only the first, second and fourth: every alternative kept the asked TURN, so when the turn was
# what brought the outline onto a thing, a safe straight move was never tried. Real robot
# 2026-11-10 (kino_sim build/real_20261110/rl_dumps): in 3 of 6 pinned rounds the policy asked to
# back out with a turn, backing straight out was safe at every step, and the shield sent nothing
# (or a turn in place) for 15 s. Now the safe alternative NEAREST the asked command is sent
# (shield_cost); the training envs (kino_sim rl/env.py, rl2/env.py) choose the same way.
# 2026-12-07: + (0.0, 0.5) half the turn on the spot, + (-0.5, 0.0) a creep straight the OTHER way (|v| <= 0.10,
# inside VX_MIN..VX_MAX). Real robot 2026-12-06 (logs/rl_dumps 20261206-1138*, -1313*, -1331*, -1336*): 5 rounds
# ended "the shield stopped it 20 times in a row" 0.7-2.6 cm from a thing; the policy asked the same
# turn-and-drive each step, every shrunk copy of it was refused, and on the points it saw straight back
# (asked forward) or straight forward (asked back) was safe at 20 of 20 stuck steps. They cost most, so
# they are sent only where every old alternative is refused (where the old shield stopped).
SHIELD_ALT = ((1.0, 1.0), (0.5, 1.0), (1.0, 0.5), (0.0, 1.0), (1.0, 0.0), (0.5, 0.0), (0.0, 0.5), (-0.5, 0.0))
ALT_TIE = 1e-4                # cost per alternative's index: equal costs keep this order
ALT_LAST = 6                  # alternatives from this index on are last resorts: +ALT_LAST_COST (old max 1.5)
ALT_LAST_COST = 2.0


def shield_cost(vx, wz):
    """How far each SHIELD_ALT is from the asked (vx, wz), in shares of each command's full range."""
    vs = VX_MAX if vx >= 0 else -VX_MIN
    return [abs(vx) * (1.0 - fv) / vs + abs(wz) * (1.0 - fw) / WZ_MAX + ALT_TIE * i
            + (ALT_LAST_COST if i >= ALT_LAST else 0.0)
            for i, (fv, fw) in enumerate(SHIELD_ALT)]


def shield(pts, vx, wz, vel, pack, known=None, models=None):
    """-> (vx, wz) to send, changed, stopped -- the order env.py uses. known: f(bx, by) -> bool,
    is the floor at these base_link points known (known_floor.KnownFloor.known_base); with it a
    reverse may move the outline only over known floor (as kino_sim rl2/env.py REVERSE_KNOWN).
    The safe SHIELD_ALT nearest the asked command is sent; none safe = stop. models: MEASURED for
    rl2 (safe for every measured model); None = the old single model (v002)."""
    if pts is not None and len(pts):
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < SHIELD_NEAR_M]
    cost = shield_cost(vx, wz)
    for i in sorted(range(len(SHIELD_ALT)), key=cost.__getitem__):
        fv, fw = SHIELD_ALT[i]
        cv, cw = fv * vx, fw * wz
        if not any(sweep_hits(pts, cv, cw, vel, pack, known=known, model=mdl) for mdl in (models or (None,))):
            return cv, cw, i > 0, False
    return 0.0, 0.0, True, True
