"""Spot rotate and sideways creep: one leg at a time steps to the front of its range, then all
four feet push back a quarter stride, which moves the body."""
from ..constants import A, B, C, D
from .common import PAUSE


def spot_rotate(q, direction=1):
    """Turn on the spot: direction +1 = left (counter-clockwise from above), -1 = right.  The
    legs swing in order round the body (A,B,C,D for left, D,C,B,A for right), starting with the
    leg furthest behind, so the lifted leg's two neighbours are always the most advanced feet and
    the CoM stays inside the three feet on the ground (sim/: >= 0.75 cm on the first cycle from
    the creep stance, ~1.9 cm after).  No re-planting needed."""
    if q.spotRotateDirection != direction:
        # Entering the spot rotate: where are the feet now, as offsets along the turn?
        if q.spotRotateDirection is None:
            y = {n: q.footY[n] for n in (A, B, C, D)}
        else:
            y = {n: _leg_y(n, q.spotRotateTheta[n], q.spotRotateDirection) for n in (A, B, C, D)}
        q.spotRotateTheta = {n: _leg_y(n, y[n], direction) for n in (A, B, C, D)}   # _leg_y is its own inverse
        cycle = [A, B, C, D] if direction > 0 else [D, C, B, A]
        k = cycle.index(min(cycle, key=lambda n: q.spotRotateTheta[n]))
        q.spotRotateOrder = cycle[k:] + cycle[:k]
        q.spotRotateDirection = direction
    sign = {n: _leg_y(n, 1, direction) for n in (A, B, C, D)}
    yield from quarter_push_cycle(q, q.spotRotateOrder, sign, q.spotRotateTheta, q.cfg.spot_rotate.y_min, q.cfg.spot_rotate.y_max)


def _leg_y(leg, theta, direction):
    """Leg-frame y for a tangential foot offset theta (cm, + = along the turn).  Each leg's y
    axis is square to its diagonal, i.e. tangential to the body; the left legs (A,B) and right
    legs (C,D) must push in opposite y senses for the pushes to add up to a yaw."""
    side = -1 if leg in (A, B) else 1
    return side*direction*theta


def creep_side(q, direction=1):
    """Sideways creep (crab walk): direction +1 = left, -1 = right; the heading does not change.
    Each leg's y axis is tangential (45 deg to the body), so a foot moving along its y also moves
    sideways.  For the body to go left every foot pushes right: A and C push towards +y, B and D
    towards -y (sign[n] below; flipped for right).  Swing order is the crawl order seen facing the
    way it walks (rear, front on one side, then rear, front on the other), starting with the leg
    furthest behind, so it can start from wherever the feet are (creep stance, a spot rotate, ...)."""
    sign = {A: -direction, B: direction, C: -direction, D: direction}
    cycle = [C, B, D, A] if direction > 0 else [A, D, B, C]
    p = {n: sign[n]*q.footY[n] for n in (A, B, C, D)}   # progress along the walk; the push lowers it
    k = cycle.index(min(cycle, key=lambda n: p[n]))
    yield from quarter_push_cycle(q, cycle[k:] + cycle[:k], sign, p, q.cfg.creep_side.y_min, q.cfg.creep_side.y_max)
    q.spotRotateDirection = None


def quarter_push_cycle(q, order, sign, p, Y_MIN, Y_MAX):
    """One cycle of spot_rotate / creep_side: each leg in `order` steps to the front of its
    range, then all four feet push back a quarter stride.  p[n] is leg n's progress along the
    motion (updated in place); its leg-frame y is sign[n]*p[n]."""
    quarter = (Y_MAX - Y_MIN)/4
    for n in order:
        yield from q.Legs[n].step(sign[n]*p[n], sign[n]*Y_MAX)      # step to the front of the range
        p[n] = Y_MAX
        yield PAUSE
        for m in (A, B, C, D):                                      # all four push back: the body moves
            p[m] -= quarter
            q.Legs[m].setLegPos(q.cfg.creep.default_x, sign[m]*p[m], q.Legs[m].z)
        yield PAUSE
    for n in (A, B, C, D):          # keep the creep's record of the feet current (the other gaits start from it)
        q.footY[n] = sign[n]*p[n]
