"""The gaits.  Each is a generator over a Quadruped: it moves the legs and `yield`s the seconds
the servos need after each move (see runner.py).  Use `yield from gait(q)` or
`runner.drive(gait(q), hw.sleep)`; calling one on its own does nothing.

    creep.py         creep, creep_turn (and creep with touch-down feedback)
    trot.py          trot, forwards and backwards
    quarter_push.py  spot_rotate, creep_side
"""
