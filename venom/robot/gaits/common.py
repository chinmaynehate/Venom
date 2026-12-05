"""Pieces the gaits share."""

PAUSE = 0.1     # s between the moves of a creep / quarter-push cycle


def stride_ranges(Y_MAX, Y_MIN, diffFactor=None):
    """Foot range (y from, y to) of the left and right legs for creep / trot.  diffFactor turns
    by shortening one side's stride: > 0 the right side's, < 0 the left side's.
    Returns left_Y_MAX, left_Y_MIN, right_Y_MAX, right_Y_MIN."""
    if diffFactor is None:
        return Y_MAX, Y_MIN, Y_MAX, Y_MIN
    if diffFactor >= 0:       # turn right
        return Y_MAX, Y_MIN, Y_MAX*(1.0-diffFactor)/2, Y_MIN*(1.0-diffFactor)/2
    # turn left
    return Y_MAX*(1.0+diffFactor)/2, Y_MIN*(1.0+diffFactor)/2, Y_MAX, Y_MIN
