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


class Stepper:
    """Plays gait cycles in fixed time slices, for a controller that acts every control period
    (an RL policy at 50 Hz) while a gait keeps running underneath.

        stepper = Stepper(lambda: venom.cycle(CREEP))      # a factory: a new cycle each time
        stepper.run_for(0.02, hw.sleep)                    # advance the gait by 20 ms

    A gait's move happens when the generator is advanced; the wait it yields is then spent in
    slices of at most the control period.  When a cycle ends the next one starts.
    """

    def __init__(self, cycle):
        self.cycle = cycle
        self.gait = None
        self.remaining = 0.0        # seconds of the current wait still to spend

    def run_for(self, dt, sleep):
        """Spend dt seconds: call sleep(slice) as needed; start the next move whenever a wait is over."""
        spent = 0.0
        while dt - spent > 1e-12:
            if self.remaining <= 1e-12:
                if self.gait is None:
                    self.gait = self.cycle()
                try:
                    self.remaining = next(self.gait)
                except StopIteration:
                    self.gait = None
                    continue
            part = min(self.remaining, dt - spent)
            sleep(part)
            self.remaining -= part
            spent += part
