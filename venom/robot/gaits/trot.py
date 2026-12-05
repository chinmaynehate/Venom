"""Trot: diagonal pairs of legs, B+D then A+C."""
from ..constants import A, B, C, D
from .common import stride_ranges


def trot(q, diffFactor=None, direction=1):
    """One trot cycle (two half cycles).  direction -1 trots backwards."""
    left_Y_MAX, left_Y_MIN, right_Y_MAX, right_Y_MIN = stride_ranges(q.cfg.trot.y_max, q.cfg.trot.y_min, diffFactor)
    if direction < 0:
        right_Y_MAX, right_Y_MIN = right_Y_MIN, right_Y_MAX
        left_Y_MAX, left_Y_MIN = left_Y_MIN, left_Y_MAX

    # B and D step forward while A and C push back; then the other way round
    yield from trot_half(q, swing=[(B, right_Y_MIN, right_Y_MAX), (D, -left_Y_MAX, -left_Y_MIN)],
                         push=[(A, left_Y_MIN), (C, -right_Y_MAX)])
    yield from trot_half(q, swing=[(A, left_Y_MIN, left_Y_MAX), (C, -right_Y_MAX, -right_Y_MIN)],
                         push=[(B, right_Y_MIN), (D, -left_Y_MAX)])


def trot_half(q, swing, push):
    """Half a trot cycle: the swing pair [(leg, from_y, to_y)] steps forward while the other
    pair [(leg, y)] pushes back."""
    t = q.cfg.trot
    for n, from_y, to_y in swing:           # lift
        q.Legs[n].setLegPos(t.default_x, from_y, t.step_up_z)
    yield t.delay
    for n, from_y, to_y in swing:           # swing forward
        q.Legs[n].setLegPos(t.default_x, to_y, t.step_up_z)
    for n, y in push:                       # the other pair pushes back
        q.Legs[n].setLegPos(t.default_x, y, t.default_z)
    yield t.delay
    for n, from_y, to_y in swing:           # drop
        q.Legs[n].setLegPos(t.default_x, to_y, t.default_z)
    yield t.delay
