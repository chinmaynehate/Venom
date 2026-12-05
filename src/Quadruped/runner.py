"""Gaits are generators: each `yield dt` means "the servos need dt seconds to get there".
A runner decides what that means.  This one drives a gait to the end, calling `sleep(dt)` for
every yield: time.sleep on the robot, the physics stepper in the sim.  A different runner could
interleave several generators, or step an RL environment one yield at a time.
"""


def drive(gait, sleep):
    """Run the generator `gait` to completion, calling sleep(dt) for each yielded dt.
    Returns the generator's return value."""
    try:
        while True:
            sleep(next(gait))
    except StopIteration as done:
        return done.value
