"""Autonomous demo: Venom walks to a goal on its own, with its own gait code - no keyboard.

  .venv/bin/python sim/demo.py                              # live window, harsh gravel, goal 1.4 m / 1.0 m away
  .venv/bin/python sim/demo.py --video sim/demo_gravel.mp4  # headless, saves a video
  .venv/bin/python sim/demo.py --goal 1.2,-0.8 --goal 0,0   # waypoints, visited in order
  .venv/bin/python sim/demo.py --terrain flat --odometry    # dead reckoning only

The goal is the yellow flag; it counts as reached within --reach of the body centre.
Steering uses the gaits themselves: SpotRotate to face the goal when it is more than 25 deg off,
CreepTurn left / right for 6..25 deg, straight Creep otherwise.  Heading comes from the IMU yaw
(Core/IMU.read), as on the robot.  Position: the robot code has no position sensor, so by
default the demo takes the body position from the sim, standing in for a camera / GPS / mocap
fix; --odometry uses dead reckoning instead (IMU heading + gait cycles at the code's nominal
stride), which on rough ground, where steps slip and stall, stops short of the goal.
The default terrain is the harshest gravel the robot reliably gets across: rocks up to 8 cm,
tall stance (-19).  Walking to this goal on 5 random layouts with the realistic IMU (hw_sim
IMUModel): 8 cm 5/5 reached in 110-250 s, no servo clamps; 9 cm 4/5 (wedged in the fifth).

If the body stops moving for a few cycles (wedged on a rock), it sidesteps out with CreepSide,
alternating sides and stepping further each time, then heads for the goal again.

Window keys: + / - sim speed, T trail, C clear trail, Esc quit; mouse orbits / zooms.
"""
import argparse, contextlib, io, math, os, sys
sys.path.insert(0, os.path.dirname(__file__))
import hw_sim
from sim_window import SimWindow, FAMILY, mode_ids, needs_creep_stance

ON_COURSE = 6       # deg: creep straight within this heading error
SPOT_TURN = 25      # deg: above this, turn on the spot instead of creep-turning
CORNER_DONE = 7     # deg: a spot-rotate turn ends within this
STALL_CYCLES = 6    # walking cycles looked back over to spot a stall (wedged on a rock)
STALL_DIST = 0.03   # m: moved less than this in STALL_CYCLES cycles = stalled
SIDESTEP = 3        # sideways creep cycles to get out of a stall


def wrap(a):
    return (a + 180) % 360 - 180


class DemoWindow(SimWindow):
    def __init__(self, world):
        super().__init__(world, "Venom - autonomous demo",
                         "Autonomous: no keyboard control.   +/- speed   T trail   C clear trail   Esc quit")
        self.task = self.gait = self.target = ""
        self.cam.distance, self.cam.elevation = 1.6, -35

    def hud_rows(self):
        return [("Mode", "autonomous: walk to goal"), ("Task", self.task), ("Gait", self.gait), ("Target", self.target)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--terrain", default="gravel", choices=["gravel", "flat"])
    ap.add_argument("--rough", type=float, default=8.0, help="gravel: tallest rock in cm (default 8)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--stance", type=float, help="creep stance z in cm (default: -19 on gravel >= 6 cm, else the code's -17)")
    ap.add_argument("--goal", action="append", help="goal x,y in metres from the start (x forward, y left); "
                    "repeat for waypoints.  Default 1.4,1.0")
    ap.add_argument("--reach", type=float, default=0.10, help="goal reached within this many metres")
    ap.add_argument("--odometry", action="store_true", help="dead reckoning instead of the sim's position fix")
    ap.add_argument("--max-seconds", type=float, default=600, help="give up after this much sim time")
    ap.add_argument("--speed", type=float, default=4.0, help="window: sim seconds per real second")
    ap.add_argument("--video", help="headless: save a video instead of opening a window")
    ap.add_argument("--video-speed", type=float, default=4.0, help="video plays this many times faster than real time")
    ap.add_argument("--ideal-imu", action="store_true", help="perfect IMU (true angles, no noise or lag) instead of the MPU-9250 model")
    ap.add_argument("--summary", help="write the results as JSON to this file (used by sim/test_demos.py)")
    ap.add_argument("--headless", action="store_true", help="no window, no video: just print the result")
    ap.add_argument("--shot", help="window: save its last frame (png)")
    a = ap.parse_args()

    terrain = ("gravel", a.rough / 100, a.seed) if a.terrain == "gravel" else None
    world = hw_sim.SimWorld(record=a.video, fps=30 / a.video_speed, terrain=terrain, imu="ideal" if a.ideal_imu else "realistic")
    if a.video:
        world.cam.distance, world.cam.azimuth, world.cam.elevation = 1.5, 135, -35
    win = None if (a.video or a.headless) else DemoWindow(world)
    if win is not None:
        world.viewer, world.time_scale = win, a.speed

    def show(**kw):
        if win is not None:
            for k_, v_ in kw.items():
                setattr(win, k_, v_)

    with hw_sim.install(world):
        with contextlib.redirect_stdout(io.StringIO()):
            import constants as k
            from Quadruped import Quadruped
            import IMU
        MODES = mode_ids(k)
        venom = Quadruped(k.servoId)
        venom.setParams(k.dirVector, k.FixedPoints)
        world.bind(venom)
        stance = a.stance if a.stance else (-19 if terrain and a.rough >= 6 else venom.creep.DEFAULT_Z)
        start_z = hw_sim.vm.START_Z + (venom.creep.DEFAULT_Z - stance) / 100
        venom.creep.DEFAULT_Z = stance
        venom.go2CreepStartPosition()
        world.snap_to_ctrl(start_z)

        stride = 2 * venom.creep.totalShiftSize / 100            # m per creep cycle (nominal)
        turn_stride = stride * (1 - venom.creep.TURN_FACTOR / 2)  # CreepTurn: mean of both sides
        state = {"family": "creep", "odo": [0.0, 0.0]}
        log = []
        robot_out = io.StringIO()

        def heading():
            return IMU.read()[0]                                  # yaw, deg, + = left

        def position():
            if a.odometry:
                return tuple(state["odo"])
            return tuple(world.trunk_pose()[0][:2])

        def step(gait, dist=0.0):
            if needs_creep_stance(state["family"], FAMILY[gait]):
                venom.go2CreepStartPosition(); world.advance(0.4)
            state["family"] = FAMILY[gait]
            show(gait=gait.replace("_", " "))
            log.append((round(world.d.time, 1), gait))
            h0 = heading()
            venom.walkOnce(MODES[gait])
            if dist:                                              # dead reckoning along the mean heading
                h = math.radians(h0 + wrap(heading() - h0) / 2)
                state["odo"][0] += dist * math.cos(h); state["odo"][1] += dist * math.sin(h)

        def go_to(gx, gy, task):
            trace, side = [], 0                                   # positions after each walking cycle
            while True:
                x, y = position()
                trace.append((x, y))
                if not a.odometry and len(trace) > STALL_CYCLES and \
                        math.dist(trace[-1], trace[-1 - STALL_CYCLES]) < STALL_DIST:
                    side += 1                                     # stalled: step sideways, alternate sides
                    gait = "side_left" if side % 2 else "side_right"
                    show(task=f"{task}: stuck, stepping {gait[5:]}")
                    for _ in range(SIDESTEP * (1 + side // 2)):
                        step(gait)
                    trace = []
                    continue
                dist = math.hypot(gx - x, gy - y)
                if dist < a.reach:
                    return
                err = wrap(math.degrees(math.atan2(gy - y, gx - x)) - heading())
                show(task=f"{task}: {dist*100:.0f} cm to go",
                     target=f"goal ({gx:+.2f}, {gy:+.2f}) m, bearing off by {err:+.0f} deg")
                if abs(err) > SPOT_TURN:
                    while abs(err) > CORNER_DONE:
                        step("spot_rotate_left" if err > 0 else "spot_rotate_right")
                        x, y = position()
                        err = wrap(math.degrees(math.atan2(gy - y, gx - x)) - heading())
                elif err > ON_COURSE:
                    step("creep_turn_left", turn_stride)
                elif err < -ON_COURSE:
                    step("creep_turn_right", turn_stride)
                else:
                    step("creep", stride)

        goals = [tuple(float(v) for v in g.split(",")) for g in (a.goal or ["1.4,1.0"])]
        reached = []
        try:
            with contextlib.redirect_stdout(robot_out):
                world.advance(0.5)
                world.reset_trail()
                p0 = world.trunk_pose()[0]
                world.t_limit = world.d.time + a.max_seconds
                for i, (gx, gy) in enumerate(goals):
                    world.goal = (p0[0] + gx, p0[1] + gy, 0.0, a.reach)
                    go_to(p0[0] + gx, p0[1] + gy, f"goal {i + 1}/{len(goals)}")
                    reached.append(round(world.d.time, 1))
                show(task="goal reached", gait="standing", target="")
                world.t_limit = None
                world.advance(3.0)
                if win is not None:                                # stay open until closed
                    while True:
                        world.advance(0.1)
        except hw_sim.StopSim:
            pass
    p, yaw, roll, pitch = world.trunk_pose()
    clamps = robot_out.getvalue().count("Angle Limit")
    counts = {}
    for _, g in log:
        counts[g] = counts.get(g, 0) + 1
    print(f"terrain {a.terrain}" + (f" (rocks up to {a.rough:g} cm, seed {a.seed})" if terrain else "") +
          f", stance z {stance:g} cm: {len(log)} gait cycles in {world.d.time:.0f} s sim, servo clamps {clamps}, "
          f"peak tilt {world.max_tilt:.1f} deg")
    print("gaits used: " + ", ".join(f"{g} x{c}" for g, c in counts.items()))
    for i, (gx, gy) in enumerate(goals):
        print(f"goal {i + 1} ({gx:+.2f}, {gy:+.2f}) m: " +
              (f"reached at {reached[i]:.0f} s" if i < len(reached) else "NOT reached"))
    gx, gy = goals[-1]
    print(f"ended at x {p[0]*100:+.1f} y {p[1]*100:+.1f} cm, {math.hypot(p[0]-gx, p[1]-gy)*100:.0f} cm from the "
          f"last goal (true position), heading {yaw:+.1f} deg" + (" [odometry navigation]" if a.odometry else ""))
    if a.summary:
        import json
        with open(a.summary, "w") as f:
            json.dump({"terrain": a.terrain, "rough_cm": a.rough, "seed": a.seed, "stance": stance,
                       "goals": goals, "goal_times": reached, "goals_reached": len(reached),
                       "sim_time": world.d.time, "cycles": len(log), "gaits": counts, "servo_clamps": clamps,
                       "peak_tilt_deg": world.max_tilt, "end_xy_cm": [p[0] * 100, p[1] * 100],
                       "end_miss_cm": math.hypot(p[0] - goals[-1][0], p[1] - goals[-1][1]) * 100}, f, indent=1)
    if win is not None:
        if a.shot:
            win.save_png(a.shot)
        win.close()
    if a.video:
        world.fps = 30                                         # captured at 30/speed fps, played at 30
        world.save_video(a.video)
        print(f"video: {a.video} ({len(world.frames)} frames, {a.video_speed:g}x real time)")


if __name__ == "__main__":
    main()
