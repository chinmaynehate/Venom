"""Trot: diagonal pairs of legs, B+D then A+C."""
from constants import A, B, C, D
from gaits.common import stride_ranges


def trot(q, diffFactor=None, direction=1):
    """One trot cycle (two half cycles).  direction -1 trots backwards."""
    left_Y_MAX, left_Y_MIN, right_Y_MAX, right_Y_MIN = stride_ranges(q.trot.Y_MAX, q.trot.Y_MIN, diffFactor)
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
    t = q.trot
    for n, from_y, to_y in swing:           # lift
        q.Legs[n].setLegPos(t.DEFAULT_X, from_y, t.Z_STEP_UP_HEIGHT)
    yield t.trotDelay
    for n, from_y, to_y in swing:           # swing forward
        q.Legs[n].setLegPos(t.DEFAULT_X, to_y, t.Z_STEP_UP_HEIGHT)
    for n, y in push:                       # the other pair pushes back
        q.Legs[n].setLegPos(t.DEFAULT_X, y, t.DEFAULT_Z)
    yield t.trotDelay
    for n, from_y, to_y in swing:           # drop
        q.Legs[n].setLegPos(t.DEFAULT_X, to_y, t.DEFAULT_Z)
    yield t.trotDelay
