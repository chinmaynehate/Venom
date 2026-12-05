"""Creep: one leg at a time, the body shifting forward between legs."""
from constants import A, B, C, D, dropDownMax, touchDownClearance, touchDownHoldGain
from gaits.common import PAUSE, stride_ranges


def creep(q, diffFactor=None, feedback=False):
    """Static creep, one leg at a time.  feedback=True (CREEP_DYN): each foot finds the ground
    with the IMU (Leg.step_with_touchdown) and the body height is held (hold_body_height).
    diffFactor shortens the front legs' stride against the rear legs' (see stride_ranges)."""
    left_Y_MAX, left_Y_MIN, right_Y_MAX, right_Y_MIN = stride_ranges(q.creep.Y_MAX, q.creep.Y_MIN, diffFactor)
    stride = {A: (left_Y_MIN, left_Y_MAX), D: (left_Y_MIN, left_Y_MAX),
              B: (-right_Y_MAX, -right_Y_MIN), C: (-right_Y_MAX, -right_Y_MIN)}

    def swing(n):
        if feedback:
            yield from q.Legs[n].step_with_touchdown(*stride[n])
        else:
            yield from q.Legs[n].step(*stride[n])
        q.footY[n] = stride[n][1]
        if feedback:
            hold_body_height(q)

    # A,D take the front-to-back stride of the left side, B,C of the right; a turn shortens one
    # pair's body shift to match
    if diffFactor is None:
        scale = [1.0, 1.0, 1.0, 1.0]
    elif diffFactor >= 0:
        scale = [1.0, 1-abs(diffFactor), 1-abs(diffFactor), 1.0]
    else:
        scale = [1-abs(diffFactor), 1.0, 1.0, 1-abs(diffFactor)]
    yield from creep_sequence(swing, lambda: q.shiftBody(scale))


def creep_turn(q, diffFactor):
    """Creep forward while turning: diffFactor in (0, 1] turns right, [-1, 0) turns left (same
    sign convention as creep / trot).  The legs on the inside of the turn take a shorter stride,
    (1-|diffFactor|) of the full one.  |diffFactor| is capped at Creep.MAX_TURN_FACTOR: sharper
    than that the CoM leaves the support (sim/); turn on the spot with spot_rotate instead.
    creep(diffFactor) shortens A,D against B,C - the front pair against the rear pair - which
    does not steer; here the split is by side: A,B left, C,D right.  Same swing order, pauses and
    body shifts as creep; each foot's range is the creep's own range shrunk about its middle, so
    the stance stays creep-like."""
    inner = 1.0 - min(abs(diffFactor), q.creep.MAX_TURN_FACTOR)
    scale = [inner, inner, 1.0, 1.0] if diffFactor < 0 else [1.0, 1.0, inner, inner]
    mean = q.creep.Y_MEAN

    def stride(n):
        # (from_y, to_y) of leg n's swing; A,D step over [Y_MIN, Y_MAX], B,C over its mirror
        lo = mean - scale[n]*(mean - q.creep.Y_MIN)
        hi = mean + scale[n]*(q.creep.Y_MAX - mean)
        return (lo, hi) if n in (A, D) else (-hi, -lo)

    def swing(n):
        yield from q.Legs[n].step(q.footY[n], stride(n)[1])
        q.footY[n] = stride(n)[1]

    yield from creep_sequence(swing, lambda: q.shiftBody(scale))


def creep_sequence(swing, shift):
    """The creep's leg order and pauses, shared by creep and creep_turn: step leg A forward,
    shift the body, step C and D, shift again, step B.  swing(n) is a generator that steps
    leg n forward (and records its new y); shift() moves the body forward."""
    yield from swing(A)
    yield PAUSE
    shift()
    yield PAUSE
    yield from swing(C)
    yield PAUSE
    yield from swing(D)
    yield PAUSE
    shift()
    yield PAUSE         # let the body shift over A,C,D before B lifts (else it tips toward B)
    yield from swing(B)
    yield PAUSE


def hold_body_height(q):
    """CREEP_DYN: each leg's stance height comes from its own touch-down, so on its own the
    body height drifts: a leg placed short lowers the body, the next foot then touches sooner and
    is placed short too, until every leg sits at the lift height and the feet no longer clear the
    ground.  So after each placement the four legs move together to keep their mean at the creep
    stance height; the differences between them, which follow the ground, stay.  Each leg stays
    within dropDownMax and touchDownClearance below its lift height."""
    shift = touchDownHoldGain*(q.creep.DEFAULT_Z - sum(leg.z for leg in q.Legs)/4)
    for n in (A, B, C, D):
        leg = q.Legs[n]
        leg.z = max(dropDownMax, min(leg.Z_STEP_UP_HEIGHT - touchDownClearance, leg.z + shift))
        leg.setLegPos(q.creep.DEFAULT_X, q.footY[n], leg.z)
