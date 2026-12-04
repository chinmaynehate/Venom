"""Drive Venom with the keyboard, using its own gait code (Quadruped.walkOnce), in a 3D window.

  .venv/bin/python sim/teleop.py                      # flat floor, 3x speed
  .venv/bin/python sim/teleop.py --speed 5 --slope 10 --on-slope
  .venv/bin/python sim/teleop.py --rough 2                # bumpy ground ahead
  .venv/bin/python sim/teleop.py --terrain blocks --rough 4   # rubble; also stairs, hill
  .venv/bin/python sim/teleop.py --terrain gravel            # 4 x 4 m of gravel and stones all round

Keys (hold; a short tap runs one gait cycle):
  W           creep forward                  Shift+W    trot forward
  W + A / D   creep forward turning left / right (CreepTurn)
  S           trot backward (TROT_BACK)
  A / D       sideways creep left / right (CreepSide)
  Q / E       spot rotate left / right (SpotRotate)
  L           slope levelling on / off (Quadruped.levelBody, from the IMU)
  H           tall stance on / off (creep stance z -17 -> -19: 5 cm foot lift, for stairs and
              rubble; less stable on slopes)
  + / -       sim speed up / down          R  reset      T  trail on/off      C  clear trail
  mouse       left-drag orbit, right-drag pan, scroll zoom              Esc  quit

The gait code runs one whole cycle per call (it is blocking, as on the robot), so a key change
takes effect when the current cycle ends.  Switching between gait families goes through the
code's own go2CreepStartPosition() where the next gait needs the creep stance (after a trot,
and into creep from a spot rotate or a sideways creep).

Headless test / demo video:
  .venv/bin/python sim/teleop.py --script "w:8,wd:8,q:6,a:6,s:5" --video sim/teleop_demo.mp4
"""
import argparse, contextlib, io, math, os, sys, time
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(__file__))
import hw_sim

HELP = ("W creep   Shift+W trot   W+A/W+D turn   S back\n"
        "A/D sideways   Q/E spot rotate   L levelling   H tall stance\n"
        "+/- speed   "
        "R reset   T trail   C clear trail   Esc quit")


def choose(k):
    """Gait mode name from the set of keys held ('w','a','s','d','q','e','shift')."""
    q, e = "q" in k, "e" in k
    if q != e:
        return "spot_rotate_left" if q else "spot_rotate_right"
    if "s" in k:
        return "trot_back"
    a, d = "a" in k, "d" in k
    if "w" in k:
        if a != d:
            return "creep_turn_left" if a else "creep_turn_right"
        return "trot" if "shift" in k else "creep"
    if a != d:
        return "side_left" if a else "side_right"
    return None


FAMILY = {"creep": "creep", "creep_turn_left": "creep", "creep_turn_right": "creep",
          "trot": "trot", "trot_back": "trot", "spot_rotate_left": "spot", "spot_rotate_right": "spot",
          "side_left": "side", "side_right": "side"}


def needs_creep_stance(prev, new):
    """The creep-family gaits start from the creep stance; spot rotate / sideways start from the
    creep's foot record, which a trot does not keep."""
    return (prev == "trot" and new != "trot") or (new == "creep" and prev in ("spot", "side"))


class GameWindow:
    """A GLFW window with the same interface hw_sim's viewer pacing uses (is_running, sync,
    lock, cam, user_scn), plus the keyboard state."""
    KEYS = None

    def __init__(self, world, size=(1280, 800)):
        import glfw
        self.glfw, self.world = glfw, world
        if not glfw.init():
            raise RuntimeError("GLFW init failed")
        glfw.window_hint(glfw.SAMPLES, 4)
        self.win = glfw.create_window(*size, "Venom - keyboard drive", None, None)
        glfw.make_context_current(self.win)
        glfw.swap_interval(0)
        m = world.m
        self.scn = mujoco.MjvScene(m, maxgeom=20000)
        self.user_scn = mujoco.MjvScene(m, maxgeom=1)       # hw_sim draws a trail here; unused
        self.ctx = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.cam.trackbodyid = world._trunk
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 1.0, 135, -25
        self.KEYS = {"w": glfw.KEY_W, "a": glfw.KEY_A, "s": glfw.KEY_S, "d": glfw.KEY_D,
                     "q": glfw.KEY_Q, "e": glfw.KEY_E}
        self.taps = set()            # keys pressed since the last gait choice (short taps count)
        self.events = []             # 'reset', 'clear'
        self.status = ""
        self.level_text = "off"
        self.stance_text = ""
        self._next_render = 0.0
        self._mouse = None
        glfw.set_key_callback(self.win, self._on_key)
        glfw.set_mouse_button_callback(self.win, self._on_button)
        glfw.set_cursor_pos_callback(self.win, self._on_move)
        glfw.set_scroll_callback(self.win, self._on_scroll)

    # -- hw_sim viewer interface --
    def is_running(self):
        return not self.glfw.window_should_close(self.win)

    def lock(self):
        return contextlib.nullcontext()

    def sync(self):
        self.glfw.poll_events()
        now = time.perf_counter()
        if now >= self._next_render:
            self.render()
            # a frame costs ~18 ms at Retina size with shadows: give drawing at most ~half the
            # time (<= 60 fps), the rest goes to the physics so the sim keeps --speed
            cost = time.perf_counter() - now
            self._next_render = now + max(1 / 60, 2 * cost)

    def close(self):
        self.glfw.destroy_window(self.win)
        self.glfw.terminate()

    # -- input --
    def held(self):
        g = self.glfw
        k = {n for n, code in self.KEYS.items() if g.get_key(self.win, code) == g.PRESS}
        if g.get_key(self.win, g.KEY_LEFT_SHIFT) == g.PRESS or g.get_key(self.win, g.KEY_RIGHT_SHIFT) == g.PRESS:
            k.add("shift")
        return k

    def keys_for_next_cycle(self):
        k = self.held()
        if not (k - {"shift"}):
            k |= self.taps
        self.taps = set()
        return k

    def _on_key(self, win, key, scancode, action, mods):
        g = self.glfw
        if action != g.PRESS:
            return
        for n, code in self.KEYS.items():
            if key == code:
                self.taps.add(n)
                if mods & g.MOD_SHIFT:
                    self.taps.add("shift")
        w = self.world
        if key == g.KEY_ESCAPE:
            g.set_window_should_close(win, True)
        elif key in (g.KEY_EQUAL, g.KEY_KP_ADD):
            w.time_scale = min(10.0, w.time_scale * 1.5)
        elif key in (g.KEY_MINUS, g.KEY_KP_SUBTRACT):
            w.time_scale = max(0.25, w.time_scale / 1.5)
        elif key == g.KEY_R:
            self.events.append("reset")
        elif key == g.KEY_L:
            self.events.append("level")
        elif key == g.KEY_H:
            self.events.append("stance")
        elif key == g.KEY_T:
            w.show_trail = not w.show_trail
        elif key == g.KEY_C:
            w.reset_trail()

    def _on_button(self, win, button, action, mods):
        self._mouse = (button, *self.glfw.get_cursor_pos(win)) if action == self.glfw.PRESS else None

    def _on_move(self, win, x, y):
        if self._mouse is None:
            return
        button, x0, y0 = self._mouse
        self._mouse = (button, x, y)
        h = self.glfw.get_window_size(win)[1]
        act = (mujoco.mjtMouse.mjMOUSE_ROTATE_V if button == self.glfw.MOUSE_BUTTON_LEFT
               else mujoco.mjtMouse.mjMOUSE_MOVE_V)
        mujoco.mjv_moveCamera(self.world.m, act, (x - x0) / h, (y - y0) / h, self.cam)

    def _on_scroll(self, win, dx, dy):
        mujoco.mjv_moveCamera(self.world.m, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * dy, self.cam)

    # -- drawing --
    def render(self):
        w = self.world
        fw, fh = self.glfw.get_framebuffer_size(self.win)
        vp = mujoco.MjrRect(0, 0, fw, fh)
        mujoco.mjv_updateScene(w.m, w.d, self.opt, self.pert, self.cam, mujoco.mjtCatBit.mjCAT_ALL, self.scn)
        if w.show_trail:
            w.draw_trail(self.scn, max_segments=400)
        mujoco.mjr_render(vp, self.scn, self.ctx)
        p, yaw, roll, pitch = w.trunk_pose()
        left = "Gait\nLevelling\nStance\nSpeed\nSim time\nPosition\nHeading\nTilt"
        right = (f"{self.status}\n{self.level_text}\n{self.stance_text}\n{w.time_scale:.2g}x\n{w.d.time:.1f} s\n"
                 f"x {p[0]*100:+.0f} cm, y {p[1]*100:+.0f} cm\n{yaw:+.0f} deg\n"
                 f"roll {roll:+.0f}, pitch {pitch:+.0f} deg")
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, vp, left, right, self.ctx)
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, vp, HELP, "", self.ctx)
        self.glfw.swap_buffers(self.win)


class ScriptInput:
    """Scripted key presses for headless runs: 'w:8,wd:8,q:6' = hold W 8 s, W+D 8 s, Q 6 s."""

    def __init__(self, world, script):
        self.world, self.events, self.status = world, [], ""
        self.plan, t = [], 0.0
        for part in script.split(","):
            keys, dur = part.split(":")
            keys = set(keys.replace("shift", "")) | ({"shift"} if "shift" in keys else set())
            t += float(dur)
            self.plan.append((t, keys - {"-"}))

    def start(self):
        self.t0 = self.world.d.time

    def keys_for_next_cycle(self):
        t = self.world.d.time - self.t0
        for end, keys in self.plan:
            if t < end:
                return keys
        raise hw_sim.StopSim()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, default=3.0, help="sim seconds per real second")
    ap.add_argument("--slope", type=float, help="ramp of this many degrees ahead (+x)")
    ap.add_argument("--on-slope", action="store_true", help="start on the ramp")
    ap.add_argument("--rough", type=float, help="rough ground ahead: height in cm (bump / block height, stair rise)")
    ap.add_argument("--terrain", default="bumps", choices=["bumps", "blocks", "stairs", "hill", "gravel"],
                    help="--rough style: smooth bumps, sharp-edged blocks, stairs, bumps on a hill (a 2 m patch "
                         "ahead), or gravel: a 4 x 4 m field of gravel, stones and rocks all round (--rough = "
                         "tallest rock, default 3)")
    ap.add_argument("--hill-slope", type=float, default=10.0, help="--terrain hill: slope in degrees")
    ap.add_argument("--seed", type=int, default=1, help="--rough: which random layout")
    ap.add_argument("--level", action="store_true", help="start with slope levelling on")
    ap.add_argument("--tall", action="store_true", help="start in the tall stance (H)")
    ap.add_argument("--script", help="headless: scripted keys, e.g. 'w:8,wd:8,q:6,a:6,s:5'")
    ap.add_argument("--video", help="with --script: save a video")
    ap.add_argument("--shot", help="with --script: show the game window too, save its last frame (png)")
    a = ap.parse_args()

    start_z, pitch, terrain = 0.19, 0.0, None
    if a.slope:
        x0, length = 0.35, 1.0
        if a.on_slope:
            x0, length = -0.30, 1.0 + 0.30 / math.cos(math.radians(a.slope))
            start_z += 0.30 * math.tan(math.radians(a.slope)); pitch = a.slope
        terrain = ("ramp", a.slope, x0, length)
    if a.rough:
        terrain = ("rough", a.rough / 100, a.seed, 0.25, 2.0, a.terrain, a.hill_slope)   # 2 m patch from 25 cm ahead
    if a.terrain == "gravel":
        terrain = ("gravel", (a.rough or 3) / 100, a.seed)
    world = hw_sim.SimWorld(record=a.video, terrain=terrain)
    win = None if (a.script and not a.shot) else GameWindow(world)
    if win is not None:
        world.viewer, world.time_scale = win, a.speed
    ui = ScriptInput(world, a.script) if a.script else win

    def status(text):
        ui.status = text
        if win is not None:
            win.status = text

    with hw_sim.install(world):
        with contextlib.redirect_stdout(io.StringIO()):
            import constants as k
            from Quadruped import Quadruped
        MODES = {"creep": k.CREEP, "trot": k.TROT, "trot_back": k.TROT_BACK,
                 "creep_turn_left": k.CREEP_TURN_LEFT, "creep_turn_right": k.CREEP_TURN_RIGHT,
                 "spot_rotate_left": k.SPOT_ROTATE_LEFT, "spot_rotate_right": k.SPOT_ROTATE_RIGHT,
                 "side_left": k.CREEP_SIDE_LEFT, "side_right": k.CREEP_SIDE_RIGHT}
        venom = Quadruped(k.servoId)
        venom.setParams(k.dirVector, k.FixedPoints)
        world.bind(venom)
        venom.slopeLevelling = a.level
        NORMAL_Z, TALL_Z = venom.creep.DEFAULT_Z, -19
        LIFT_Z = [leg.Z_STEP_UP_HEIGHT for leg in venom.Legs]
        if a.tall:
            venom.creep.DEFAULT_Z = TALL_Z

        def reset():
            mujoco.mj_resetData(world.m, world.d)
            venom.levelPitch = venom.levelRoll = 0.0
            venom.go2CreepStartPosition()
            world.snap_to_ctrl(start_z + (NORMAL_Z - venom.creep.DEFAULT_Z) / 100, pitch)
            world.reset_trail()

        reset()
        robot_out = io.StringIO()
        log = []                                     # (sim time, gait) per cycle
        try:
            with contextlib.redirect_stdout(robot_out):
                world.advance(0.5)
                if a.script:
                    ui.start()
                family = "creep"
                while True:
                    if ui.events:
                        if "reset" in ui.events:
                            reset(); family = "creep"
                        if ui.events.count("level") % 2:
                            venom.slopeLevelling = not venom.slopeLevelling
                            if not venom.slopeLevelling:
                                venom.levelPitch = venom.levelRoll = 0.0
                                for leg, z in zip(venom.Legs, LIFT_Z):    # levelBody moved the lift heights
                                    leg.Z_STEP_UP_HEIGHT = z
                                venom.go2CreepStartPosition(); world.advance(0.3)
                        if ui.events.count("stance") % 2:
                            venom.creep.DEFAULT_Z = NORMAL_Z if venom.creep.DEFAULT_Z == TALL_Z else TALL_Z
                            status("changing stance")
                            venom.go2CreepStartPosition(); world.advance(0.5); family = "creep"
                        ui.events.clear()
                    if win is not None:
                        tall = venom.creep.DEFAULT_Z == TALL_Z
                        win.stance_text = (f"{'tall' if tall else 'normal'} (z {venom.creep.DEFAULT_Z:g} cm, "
                                           f"{LIFT_Z[0] - venom.creep.DEFAULT_Z:g} cm lift)")
                        win.level_text = (f"on  (body {venom.levelPitch:+.0f} pitch, {venom.levelRoll:+.0f} roll)"
                                          if venom.slopeLevelling else "off")
                    gait = choose(ui.keys_for_next_cycle())
                    if gait is None:
                        status("standing")
                        world.advance(0.05)
                        continue
                    if needs_creep_stance(family, FAMILY[gait]):
                        status("back to creep stance")
                        venom.go2CreepStartPosition()
                        world.advance(0.4)
                    family = FAMILY[gait]
                    status(gait.replace("_", " "))
                    log.append((round(world.d.time, 2), gait))
                    venom.walkOnce(MODES[gait])
        except hw_sim.StopSim:
            pass
    if win is not None:
        if a.shot:
            win.render()
            fw, fh = win.glfw.get_framebuffer_size(win.win)
            rgb = np.zeros((fh, fw, 3), np.uint8)
            mujoco.mjr_readPixels(rgb, None, mujoco.MjrRect(0, 0, fw, fh), win.ctx)
            import imageio; imageio.imwrite(a.shot, rgb[::-1])
        win.close()
    p, yaw, roll, pitch_ = world.trunk_pose()
    clamps = robot_out.getvalue().count("Angle Limit")
    print(f"sim time {world.d.time:.1f} s, {len(log)} gait cycles, servo clamps {clamps}, "
          f"end at x {p[0]*100:+.1f} y {p[1]*100:+.1f} cm, heading {yaw:+.1f} deg, peak tilt {world.max_tilt:.1f} deg")
    if a.script:
        segs = []
        for t, g in log:
            if not segs or segs[-1][1] != g:
                segs.append([t, g, 0])
            segs[-1][2] += 1
        print("cycles: " + ", ".join(f"{g} x{n} (from {t:.1f}s)" for t, g, n in segs))
    if a.video:
        world.save_video(a.video); print("video:", a.video)


if __name__ == "__main__":
    main()
