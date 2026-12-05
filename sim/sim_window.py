"""Shared pieces for the interactive sims: a 3D window (camera, mouse, HUD) and the rules for
switching between Venom's gaits.  Used by teleop.py (keyboard driving) and demo.py (autonomous).
"""
import contextlib, time
import numpy as np
import mujoco

GAITS = ["creep", "trot", "trot_back", "creep_turn_left", "creep_turn_right",
         "spot_rotate_left", "spot_rotate_right", "side_left", "side_right"]

FAMILY = {"creep": "creep", "creep_turn_left": "creep", "creep_turn_right": "creep",
          "trot": "trot", "trot_back": "trot", "spot_rotate_left": "spot", "spot_rotate_right": "spot",
          "side_left": "side", "side_right": "side"}


def mode_ids(k):
    """Gait name -> the robot code's mode constant (robot/constants.py)."""
    return {"creep": k.CREEP, "trot": k.TROT, "trot_back": k.TROT_BACK,
            "creep_turn_left": k.CREEP_TURN_LEFT, "creep_turn_right": k.CREEP_TURN_RIGHT,
            "spot_rotate_left": k.SPOT_ROTATE_LEFT, "spot_rotate_right": k.SPOT_ROTATE_RIGHT,
            "side_left": k.CREEP_SIDE_LEFT, "side_right": k.CREEP_SIDE_RIGHT}


def needs_creep_stance(prev, new):
    """The creep-family gaits start from the creep stance; spot rotate / sideways start from the
    creep's foot record, which a trot does not keep.  So go through go2CreepStartPosition()
    after a trot, into creep from a spot rotate or a sideways creep, and into a spot rotate or a
    sideways creep from any other gait family: those push all four feet back a quarter stride
    before the furthest-behind ones step, and from some stances (e.g. after a left creep turn,
    into a right spot rotate) that drives leg A's hip servo, which has ~20 deg of travel towards
    -y, past its stop.  Switching direction within a spot rotate / sideways creep is fine."""
    return ((prev == "trot" and new != "trot") or (new == "creep" and prev in ("spot", "side"))
            or (new in ("spot", "side") and prev != new))


class SimWindow:
    """A GLFW window with the interface the sim viewer pacing uses (is_running, sync, lock, cam,
    user_scn).  Camera follows the robot; left-drag orbit, right-drag pan, scroll zoom; keys
    + / - sim speed, T trail on/off, C clear trail, Esc quit.  hud_rows() adds HUD lines."""

    def __init__(self, world, title="Venom", help_text="", size=(1280, 800)):
        import glfw
        self.glfw, self.world, self.help = glfw, world, help_text
        if not glfw.init():
            raise RuntimeError("GLFW init failed")
        glfw.window_hint(glfw.SAMPLES, 4)
        self.win = glfw.create_window(*size, title, None, None)
        glfw.make_context_current(self.win)
        glfw.swap_interval(0)
        m = world.m
        self.scn = mujoco.MjvScene(m, maxgeom=20000)
        self.user_scn = mujoco.MjvScene(m, maxgeom=1)       # the sim draws a trail here; unused
        self.ctx = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.cam.trackbodyid = world._trunk
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 1.0, 135, -25
        self._next_render = 0.0
        self._mouse = None
        glfw.set_key_callback(self.win, self._on_key)
        glfw.set_mouse_button_callback(self.win, self._on_button)
        glfw.set_cursor_pos_callback(self.win, self._on_move)
        glfw.set_scroll_callback(self.win, self._on_scroll)

    # -- sim viewer interface --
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
            # time (<= 60 fps), the rest goes to the physics so the sim keeps its speed
            cost = time.perf_counter() - now
            self._next_render = now + max(1 / 60, 2 * cost)

    def close(self):
        self.glfw.destroy_window(self.win)
        self.glfw.terminate()

    def save_png(self, path):
        self.render()
        fw, fh = self.glfw.get_framebuffer_size(self.win)
        rgb = np.zeros((fh, fw, 3), np.uint8)
        mujoco.mjr_readPixels(rgb, None, mujoco.MjrRect(0, 0, fw, fh), self.ctx)
        import imageio
        imageio.imwrite(path, rgb[::-1])

    # -- input --
    def _on_key(self, win, key, scancode, action, mods):
        if action == self.glfw.PRESS:
            self.on_key(key, mods)

    def on_key(self, key, mods):
        g, w = self.glfw, self.world
        if key == g.KEY_ESCAPE:
            g.set_window_should_close(self.win, True)
        elif key in (g.KEY_EQUAL, g.KEY_KP_ADD):
            w.time_scale = min(10.0, w.time_scale * 1.5)
        elif key in (g.KEY_MINUS, g.KEY_KP_SUBTRACT):
            w.time_scale = max(0.25, w.time_scale / 1.5)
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
    def hud_rows(self):
        return []

    def render(self):
        w = self.world
        fw, fh = self.glfw.get_framebuffer_size(self.win)
        vp = mujoco.MjrRect(0, 0, fw, fh)
        mujoco.mjv_updateScene(w.m, w.d, self.opt, self.pert, self.cam, mujoco.mjtCatBit.mjCAT_ALL, self.scn)
        w.draw_markers(self.scn, max_segments=400)
        mujoco.mjr_render(vp, self.scn, self.ctx)
        p, yaw, roll, pitch = w.trunk_pose()
        rows = self.hud_rows() + [
            ("Speed", f"{w.time_scale:.2g}x"), ("Sim time", f"{w.d.time:.1f} s"),
            ("Position", f"x {p[0]*100:+.0f} cm, y {p[1]*100:+.0f} cm"), ("Heading", f"{yaw:+.0f} deg"),
            ("Tilt", f"roll {roll:+.0f}, pitch {pitch:+.0f} deg")]
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, vp,
                           "\n".join(r[0] for r in rows), "\n".join(r[1] for r in rows), self.ctx)
        if self.help:
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, vp, self.help, "", self.ctx)
        self.glfw.swap_buffers(self.win)
