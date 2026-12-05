"""Run one of Venom's own gaits (unmodified Quadruped.py) in MuJoCo.

  .venv/bin/python sim/run_gait.py --gait creep --seconds 20 --video sim/creep.mp4
  .venv/bin/mjpython sim/run_gait.py --gait creep --view      # live 3D viewer (macOS: mjpython)
  .venv/bin/python sim/run_gait.py --gait creep_turn_left --seconds 60 --plot path.png
Each run walks to a goal (yellow flag) and stops there: by default a point ahead of the gait
(1 m ahead for creep / trot, the top of a ramp, 1 m into rough ground, 1 m back for trot_back,
50 cm sideways, a point on the creep turn's circle, about 96 cm radius) or, for a spot rotate, a flag 120 deg
round to face.  The gait runs open loop (no steering: sim/demo.py steers), so it stops within
--reach of the goal, or once it has passed the goal (closest approach) - the miss is printed.
--goal X,Y sets another point, --no-goal runs for --seconds instead (--seconds caps a goal run).
The whole-body CoM's path is drawn at CoM height (videos and viewer; --no-trail turns it off).
Gaits: creep | trot | trot_back | spot_rotate_left | spot_rotate_right (turn on the spot)
       | creep_turn_left | creep_turn_right (creep forward while turning; --diff sets how sharp)
       | creep_dyn (creep with IMU touch-down feedback: Creep_w_bump)
       | side_left | side_right (sideways creep: CreepSide)
  Autonomous walk to a goal with steering: sim/demo.py.   Keyboard driving: sim/teleop.py
  .venv/bin/python sim/run_gait.py --gait creep_dyn --slope 10 --seconds 120   # ramp ahead
  .venv/bin/mjpython sim/run_gait.py --gait creep --slope 10 --on-slope --view  # start on the ramp
  .venv/bin/python sim/run_gait.py --gait creep --slope 15 --on-slope --level   # IMU slope levelling
  .venv/bin/python sim/run_gait.py --gait creep_dyn --rough 2 --seconds 60   # 2 cm bumps ahead
  .venv/bin/python sim/run_gait.py --gait creep --terrain stairs --rough 3     # also blocks, hill
  .venv/bin/python sim/run_gait.py --gait creep --terrain stairs --rough 4 --stance -19   # tall stance
  .venv/bin/python sim/run_gait.py --gait creep --terrain gravel --rough 3    # gravel field all round
"""
import argparse, io, contextlib, math, sys, os
sys.path.insert(0, os.path.dirname(__file__))
import hw_sim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gait", default="creep", choices=["creep", "trot", "trot_back", "spot_rotate_left", "spot_rotate_right",
                                         "creep_turn_left", "creep_turn_right", "creep_dyn", "side_left", "side_right"])
    ap.add_argument("--seconds", type=float, help="run time (default 15 s with --no-goal; cap of 300 s on a goal run)")
    ap.add_argument("--goal", help="goal x,y in metres from the start (x forward, y left); default per gait / terrain")
    ap.add_argument("--no-goal", action="store_true", help="no goal: run the gait for --seconds")
    ap.add_argument("--reach", type=float, default=0.10, help="goal reached within this many metres")
    ap.add_argument("--payload", type=float, default=0.0, help="virtual payload on top of the controller, kg (mass only)")
    ap.add_argument("--video")
    ap.add_argument("--diff", type=float, help="turn factor 0..1 for creep_turn_* (default: Creep.TURN_FACTOR)")
    ap.add_argument("--plot", help="save a top-down plot of the path (png)")
    ap.add_argument("--overview", action="store_true", help="video / viewer camera high and far back, to see the whole path")
    ap.add_argument("--no-trail", action="store_true", help="do not draw the CoM path")
    ap.add_argument("--slope", type=float, help="put a ramp of this many degrees ahead of the robot")
    ap.add_argument("--slope-start", type=float, default=0.35, help="ramp foot, metres ahead of the start")
    ap.add_argument("--slope-length", type=float, default=1.0, help="ramp length along the incline, metres")
    ap.add_argument("--rough", type=float, help="rough ground ahead: height in cm (bump / block height, stair rise)")
    ap.add_argument("--terrain", default="bumps", choices=["bumps", "blocks", "stairs", "hill", "gravel"],
                    help="--rough style: smooth bumps, sharp-edged blocks, stairs, bumps on a hill (a 2 m patch "
                         "ahead), or gravel: a 4 x 4 m field of gravel, stones and rocks all round (--rough = "
                         "tallest rock, default 3)")
    ap.add_argument("--hill-slope", type=float, default=10.0, help="--terrain hill: slope in degrees")
    ap.add_argument("--seed", type=int, default=1, help="--rough: which random layout")
    ap.add_argument("--stance", type=float, help="creep stance height z in cm (code: -17); e.g. -19 lifts the feet 5 cm, for stairs / rubble")
    ap.add_argument("--level", action="store_true", help="slope levelling on (Quadruped.levelBody from the IMU)")
    ap.add_argument("--on-slope", action="store_true", help="start already on the ramp, tilted with it")
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--ideal-imu", action="store_true", help="perfect IMU (true angles, no noise or lag) instead of the MPU-9250 model")
    ap.add_argument("--summary", help="write the results as JSON to this file (used by sim/test_demos.py)")
    ap.add_argument("--view", action="store_true", help="live 3D viewer in real time (close it to stop)")
    ap.add_argument("--speed", type=float, default=1.0, help="viewer: sim seconds per real second (e.g. 4)")
    a = ap.parse_args()

    if a.seconds is None:
        a.seconds = 15.0 if a.no_goal else 300.0
    start_z, start_pitch = hw_sim.vm.START_Z, 0.0
    if a.slope and a.on_slope:
        # ramp foot 30 cm behind the start (clear of the hind feet), so the robot starts on the
        # incline, tilted with it; the climbing length ahead stays --slope-length
        a.slope_start = -0.30
        a.slope_length += 0.30 / math.cos(math.radians(a.slope))
        start_z += 0.30 * math.tan(math.radians(a.slope))
        start_pitch = a.slope
    terrain = ("ramp", a.slope, a.slope_start, a.slope_length) if a.slope else None
    if a.rough:
        terrain = ("rough", a.rough / 100, a.seed, 0.25, 2.0, a.terrain, a.hill_slope)   # 2 m patch from 25 cm ahead
    if a.terrain == "gravel":
        terrain = ("gravel", (a.rough or 3) / 100, a.seed)
    goal = face = None                                       # goal point (m, from the start) / bearing to face
    if a.goal:
        goal = tuple(float(v) for v in a.goal.split(","))
    elif not a.no_goal:
        sgn = -1 if a.gait.endswith("right") else 1
        if a.gait.startswith("spot_rotate"):
            face = 120 * sgn
            goal = (0.6 * math.cos(math.radians(face)), 0.6 * math.sin(math.radians(face)))
        elif a.gait.startswith("creep_turn"):
            goal = (1.14, 0.18 * sgn)                          # about 60 deg of turn along its measured path
        elif a.gait.startswith("side"):
            goal = (0.0, 0.5 * sgn)
        elif a.gait == "trot_back":
            goal = (-1.0, 0.0)
        elif a.slope:                                          # top of the ramp
            goal = ((a.slope_start + a.slope_length * math.cos(math.radians(a.slope))) - 0.15, 0.0)
        elif a.rough and a.terrain != "gravel":
            goal = (0.25 + 1.0, 0.0)                           # 1 m into the rough patch
        else:
            goal = (1.0, 0.0)
    world = hw_sim.SimWorld(record=a.video, terrain=terrain, imu="ideal" if a.ideal_imu else "realistic", payload_kg=a.payload)
    world.show_trail = not a.no_trail
    if a.video and a.overview:
        world.cam.distance, world.cam.elevation = 1.5, -55
    elif a.video and (a.slope or (a.rough and a.terrain in ("stairs", "hill"))):   # side view: the climb shows
        world.cam.distance, world.cam.azimuth, world.cam.elevation = 1.2, 90, -12
    if a.view:
        import mujoco.viewer
        world.viewer = mujoco.viewer.launch_passive(world.m, world.d)
        world.time_scale = a.speed
        world.viewer.cam.distance, world.viewer.cam.azimuth, world.viewer.cam.elevation = 0.7, 150, -18
        if a.overview:
            world.viewer.cam.distance, world.viewer.cam.elevation = 1.5, -55
        world.viewer.cam.lookat[:] = [0, 0, start_z - 0.09]
        if "--seconds" not in sys.argv and a.no_goal:
            a.seconds = 1e9                                   # run until the window is closed
    with hw_sim.install(world):
        with contextlib.redirect_stdout(io.StringIO()):          # silence "Connecting to the I2C Bus..."
            import constants as k
            from Quadruped import Quadruped
        mode = {"creep": k.CREEP, "trot": k.TROT, "trot_back": k.TROT_BACK,
                "spot_rotate_left": k.SPOT_ROTATE_LEFT, "spot_rotate_right": k.SPOT_ROTATE_RIGHT,
                "creep_turn_left": k.CREEP_TURN_LEFT, "creep_turn_right": k.CREEP_TURN_RIGHT,
                "creep_dyn": k.CREEP_DYN,
                "side_left": k.CREEP_SIDE_LEFT, "side_right": k.CREEP_SIDE_RIGHT}[a.gait]
        venom = Quadruped(k.servoId)
        venom.setParams(k.dirVector, k.FixedPoints)
        world.bind(venom)
        venom.slopeLevelling = a.level
        if a.stance:
            start_z += (venom.creep.DEFAULT_Z - a.stance) / 100
            venom.creep.DEFAULT_Z = a.stance
        venom.go2CreepStartPosition()
        world.snap_to_ctrl(start_z, start_pitch)
        world.advance(a.settle)
        p0, yaw0, *_ = world.trunk_pose()
        t0 = world.d.time
        world.max_tilt = 0.0
        world.yaw_turned = 0.0
        world.reset_trail()
        world.support_margins.clear()
        world.t_limit = t0 + a.seconds
        robot_out = io.StringIO()                                # the gait code's own prints
        com0 = world.d.subtree_com[world._trunk].copy()
        reached, closest = None, float("inf")
        status, status_t, status_cm = "not reached", None, None
        if goal:
            g = (p0[0] + goal[0], p0[1] + goal[1])
            world.set_goal(*g, a.reach)
        try:
            with contextlib.redirect_stdout(robot_out):
                while True:
                    venom.walkOnce(mode, diffFactor=a.diff)      # same gait code as on the robot
                    if not goal:
                        continue
                    p, yaw_now, *_ = world.trunk_pose()
                    d = math.hypot(g[0] - p[0], g[1] - p[1])
                    if face is not None:                         # spot rotate: facing the flag?
                        off = (math.degrees(math.atan2(g[1] - p[1], g[0] - p[0])) - yaw_now + 180) % 360 - 180
                        if abs(off) < 7:
                            reached = f"facing the goal ({off:+.0f} deg) at {world.d.time - t0:.0f} s"
                            status, status_t = "facing", world.d.time - t0
                            break
                        continue
                    if d < a.reach:
                        reached = f"reached at {world.d.time - t0:.0f} s ({d*100:.0f} cm off)"
                        status, status_t, status_cm = "reached", world.d.time - t0, d * 100
                        break
                    if closest < 2.5 * a.reach and d > closest + 0.02:   # going away again: passed it
                        reached = f"passed at {world.d.time - t0:.0f} s, closest {closest*100:.0f} cm (open loop, no steering)"
                        status, status_t, status_cm = "passed", world.d.time - t0, closest * 100
                        break
                    closest = min(closest, d)
                world.advance(1.0)                               # stand at the goal a moment
        except hw_sim.StopSim:
            pass
    p1, yaw, roll, pitch = world.trunk_pose()
    clamps = robot_out.getvalue().count("Angle Limit")
    climb = (world.d.subtree_com[world._trunk][2] - com0[2]) * 100
    dx, dy = (p1 - p0)[:2]
    dist = math.hypot(dx, dy)
    print(f"gait={a.gait} sim_time={world.d.time - t0:.1f}s unmapped_servo_writes={world.warnings} "
          f"servo_clamps={clamps}" + (f" | slope {a.slope:g} deg: CoM climbed {climb:+.1f} cm" if a.slope else ""))
    print(f"moved dx={dx*100:+.1f} cm dy={dy*100:+.1f} cm (|d|={dist*100:.1f} cm, {dist*100/max(world.d.time - t0, 1e-9):.2f} cm/s) "
          f"final height={p1[2]*100:.1f} cm yaw={yaw:.1f}\n"
          f"turned {(yaw - yaw0 + 180) % 360 - 180:+.1f} deg net ({world.yaw_turned:+.0f} deg total, "
          f"{world.yaw_turned / max(world.d.time - t0, 1e-9):+.1f} deg/s; + = left / counter-clockwise)\npeak tilt={world.max_tilt:.1f} deg (roll/pitch), final roll={roll:.1f} pitch={pitch:.1f}")
    if goal:
        print(f"goal ({goal[0]:+.2f}, {goal[1]:+.2f}) m: " + (reached or
              f"NOT reached in {world.d.time - t0:.0f} s, {math.hypot(p0[0] + goal[0] - p1[0], p0[1] + goal[1] - p1[1])*100:.0f} cm away"))
    sm = world.support_margins
    tip = None
    if sm:
        import numpy as np
        tip = np.mean([m is None or m < 0 for _, m in sm]) * 100
        on = np.array([m for _, m in sm if m is not None]) * 100
        print(f"static stability: CoM outside support / <3 feet down {tip:.1f}% of the time; "
              f"min margin with >=3 feet down {on.min():+.2f} cm")
    if a.summary:
        import json
        with open(a.summary, "w") as f:
            json.dump({"gait": a.gait, "sim_time": world.d.time - t0, "unmapped_servo_writes": world.warnings,
                       "servo_clamps": clamps, "dx_cm": dx * 100, "dy_cm": dy * 100, "dist_cm": dist * 100,
                       "turned_deg": world.yaw_turned, "peak_tilt_deg": world.max_tilt, "final_height_cm": p1[2] * 100,
                       "climb_cm": climb, "unstable_pct": tip,
                       "goal": list(goal) if goal else None, "goal_status": status if goal else None,
                       "goal_time": status_t if goal else None, "goal_miss_cm": status_cm if goal else None}, f, indent=1)
    if a.plot:
        r = world.save_trail_plot(a.plot, a.gait)
        print("path plot:", a.plot + (f" (best-fit turning radius {r:.0f} cm)" if r else ""))
    if world.viewer is not None:
        world.viewer.close()
    if a.video:
        world.save_video(a.video); print("video:", a.video, f"({len(world.frames)} frames)")


if __name__ == "__main__":
    main()
