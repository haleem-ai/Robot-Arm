#!/usr/bin/env python3
"""
5-DOF ROBOT ARM - 3D DIGITAL TWIN  (PyVista)
Embedded Systems project:  Proteus (Arduino) <--COM1/COM2--> Python

  Real mode :  python Robot_Arm.py --port COM2 --baud 9600
  Demo mode :  python Robot_Arm.py --demo        (no Proteus needed)

Control of the arm:
  HOME / PICK / PUT : REAL mode -> ONLY from the Proteus / Arduino push-buttons.
                      DEMO mode -> 3 on-screen buttons replace the Proteus push-buttons.
  Joint sliders     : 5 sliders on the right (one per joint) move the arm in BOTH modes.
                      While a slider is being used the arm follows it; a few seconds after the
                      last move the control goes back to the potentiometers (Arduino) / holds (demo).
  Mouse             : rotate / zoom.   No keyboard shortcuts, no terminal commands.
  The window always says whether it is running in DEMO or REAL mode.

PICK  : the arm goes to wherever the cube is (zone A or zone B) and grabs it.
PUT   : the arm drops the cube in the OTHER zone.
HOME  : the arm returns to the home pose (keeps holding the cube if it has it).

Requirements: pip install numpy pyvista pyserial   (pyserial is only needed in real mode)
"""
import argparse, logging, math, sys, threading, time
from collections import deque

import numpy as np
import pyvista as pv

try:
    import serial
except ImportError:
    serial = None

# ----------------------------------------------------------------------------
# Geometry and poses - MUST match the Arduino sketch (cm)
# ----------------------------------------------------------------------------
H0, L1, L2, L3 = 8.0, 12.0, 11.0, 6.0               # base height, link 1, link 2, TCP = grasp point on the gripper
                                                    # (the sketch's LT = 7.2 is the finger TIP, used only for the floor check)
E_OFF, W_OFF = 30.0, 60.0                          # joint zero offsets
NAMES = ["BASE", "SHOULDER", "ELBOW", "WRIST", "GRIPPER"]
MODES = ["MANUAL (POTS)", "HOME (AUTO)", "PICK (AUTO)", "PUT (AUTO)", "REMOTE (PYTHON)", "HOLD"]
CUBE = 3.0
GRIP_CLOSE, GRIP_OPEN = 70, 85                      # gripper angles for grasp / release
REST = [90, 90, 90, 90, 90]                         # start pose
ZA, ZB, HELD, UNKNOWN = 0, 1, 2, 3                  # cube states (same numbers as the firmware)

A_POSE = [55, 45, 129, 96]                          # arm pose touching the cube in zone A (pick zone)
B_POSE = [130, 42, 122, 100]                        # arm pose touching the cube in zone B (put zone)
CARRY = [90, 80, 110, 151, 40]
HOME_POSE = [90, 79, 98, 162, 90]
# Sequences used by the demo (identical to the Arduino firmware): (angles, seconds)
SEQ = {
    "PICK_A": [([55, 69, 111, 138, 125], 2.0), ([55, 45, 129, 96, 125], 1.5), ([55, 45, 129, 96, 40], 0.9),
               ([55, 69, 111, 138, 40], 1.5), (CARRY, 1.8)],
    "PICK_B": [([130, 65, 104, 140, 125], 2.0), ([130, 42, 122, 100, 125], 1.5), ([130, 42, 122, 100, 40], 0.9),
               ([130, 65, 104, 140, 40], 1.5), (CARRY, 1.8)],
    "PUT_B":  [([130, 65, 104, 140, 40], 2.0), ([130, 42, 122, 100, 40], 1.5), ([130, 42, 122, 100, 125], 0.9),
               ([130, 65, 104, 140, 125], 1.5), (HOME_POSE, 2.0)],
    "PUT_A":  [([55, 69, 111, 138, 40], 2.0), ([55, 45, 129, 96, 40], 1.5), ([55, 45, 129, 96, 125], 0.9),
               ([55, 69, 111, 138, 125], 1.5), (HOME_POSE, 2.0)],
}

# UI layout (sliders: both modes, HOME/PICK/PUT buttons: demo only)
SL_X0, SL_X1, SL_Y0, SL_DY = 0.74, 0.97, 0.90, 0.085      # joint-slider panel (normalised window units)
SLIDER_HOLD_S, SLIDER_RESEND_S = 4.0, 0.25                 # slider override: how long it lasts / how often SET is repeated
BTN_X0, BTN_X1 = 0.60, 0.97                                # demo HOME/PICK/PUT panel, bottom-right corner (normalised x)
BTN_HEIGHT_FRAC, BTN_MIN_PX, BTN_MAX_PX = 0.08, 44, 90     # button size follows the window height (clamped, in px)
BTN_BOTTOM_FRAC = 0.06                                     # gap between the buttons and the window bottom (fraction of height)
CMD_BUTTONS = [("HOME", "go home", "#4a90d9"),     # (name, what it does, colour)
               ("PICK", "grab cube", "#ffa500"),
               ("PUT",  "drop cube", "#2ecc71")]


# ----------------------------------------------------------------------------
# Kinematics + matrices
# ----------------------------------------------------------------------------
def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], float)

def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], float)

def Tm(x, y, z):
    m = np.eye(4); m[:3, 3] = (x, y, z); return m

def frames(angles):
    """Forward kinematics -> 4x4 frames of every link plus the TCP position."""
    yaw = math.radians(angles[0] - 90)
    p1 = math.radians(angles[1])
    p2 = p1 - math.radians(angles[2] - E_OFF)
    p3 = p2 - math.radians(angles[3] - W_OFF)
    ry = Rz(yaw)
    def at(r, z): return Tm(r * math.cos(yaw), r * math.sin(yaw), z)
    r1, z1 = L1 * math.cos(p1), H0 + L1 * math.sin(p1)
    r2, z2 = r1 + L2 * math.cos(p2), z1 + L2 * math.sin(p2)
    fk = {"turret": ry,
         "l1": at(0, H0) @ ry @ Ry(-p1),
         "l2": at(r1, z1) @ ry @ Ry(-p2),
         "l3": at(r2, z2) @ ry @ Ry(-p3)}
    fk["tcp"] = (fk["l3"] @ np.array([L3, 0, 0, 1]))[:3]
    fk["yaw"] = yaw
    return fk


# ----------------------------------------------------------------------------
# Links to the Arduino
# ----------------------------------------------------------------------------
class BaseLink:
    def __init__(self):
        self.lock = threading.Lock()
        self.angles = list(REST)
        self.mode, self.alarm, self.cube = 5, 0, ZA
        self.stamps = deque(maxlen=80)
        self.stop_flag = False
        self.port = ""
    def snapshot(self):
        with self.lock:
            now = time.time()
            rate = sum(1 for t in self.stamps if now - t < 1.0)
            live = bool(self.stamps) and now - self.stamps[-1] < 1.5
            return list(self.angles), self.mode, self.alarm, rate, live
    def _push(self, ang, mode, alarm, cube):
        with self.lock:
            self.angles, self.mode, self.alarm, self.cube = ang, mode, alarm, cube
            self.stamps.append(time.time())
    def close(self): self.stop_flag = True


class SerialLink(BaseLink):
    """Reads telemetry from the Arduino (via the virtual COM port) and sends commands."""
    def __init__(self, port, baud):
        super().__init__()
        self.port, self.baud, self.ser = port, baud, None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self.stop_flag:
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
                print(f"[serial] connected to {self.port} @ {self.baud}")
                while not self.stop_flag:
                    raw = self.ser.readline()
                    if not raw:
                        continue
                    p = raw.decode("ascii", "ignore").strip().split(",")
                    if len(p) >= 6:
                        try:
                            v = [int(x) for x in p]
                        except ValueError:
                            continue
                        self._push([max(0, min(180, x)) for x in v[:5]], v[5],
                                   v[6] if len(v) > 6 else 0, v[7] if len(v) > 7 else ZA)
            except Exception as ex:                       # port missing / busy -> retry
                print(f"[serial] {ex} - retrying in 2 s")
                time.sleep(2.0)
            finally:
                try:
                    if self.ser: self.ser.close()
                except Exception:
                    pass

    def send(self, cmd):
        try:
            if self.ser and self.ser.is_open:
                self.ser.write((cmd + "\n").encode()); return True
        except Exception as ex:
            print("[serial] write failed:", ex)
        return False


class DemoLink(BaseLink):
    """Software emulation of the Arduino firmware (testing without Proteus)."""
    def __init__(self):
        super().__init__()
        self.port = "DEMO"
        self.cur = [float(x) for x in REST]
        self.mode, self.seq, self.idx, self.t0, self.start = 5, None, 0, 0.0, None
        self.target, self.remote_t = list(self.cur), 0.0
        self.cube_real, self.held_from, self.cube_new = ZA, ZA, None
        threading.Thread(target=self._run, daemon=True).start()

    def _begin(self, seq, mode, cube_new=None):
        self.start, self.idx, self.t0, self.seq = list(self.cur), 0, time.time(), seq
        self.mode, self.cube_new = mode, cube_new

    def send(self, cmd):
        c = self.cube_real
        if cmd == "HOME":
            self._begin([(HOME_POSE[:4] + [40 if c == HELD else 90], 2.2)], 1)
        elif cmd == "PICK":
            if c == ZA:   self.held_from = ZA; self._begin(SEQ["PICK_A"], 2, HELD)
            elif c == ZB: self.held_from = ZB; self._begin(SEQ["PICK_B"], 2, HELD)
            else: return False
        elif cmd == "PUT":
            if c != HELD: return False
            if self.held_from == ZA: self._begin(SEQ["PUT_B"], 3, ZB)
            else:                    self._begin(SEQ["PUT_A"], 3, ZA)
        elif cmd.startswith("CUBE ") and self.mode not in (1, 2, 3):
            try:
                v = int(cmd[5:])
                if 0 <= v <= 3:
                    if v == HELD and c <= ZB: self.held_from = c
                    self.cube_real = v
            except ValueError:
                return False
        elif cmd.startswith("SET ") and self.mode not in (1, 2, 3):
            try:
                self.target = [max(0.0, min(180.0, float(x))) for x in cmd[4:].split(",")][:5]
                self.remote_t, self.mode = time.time(), 4
            except ValueError:
                return False
        return True

    def _run(self):
        while not self.stop_flag:
            if self.mode in (1, 2, 3):
                goal, dur = self.seq[self.idx]
                t = (time.time() - self.t0) / dur
                if t >= 1:
                    self.cur = [float(x) for x in goal]; self.start = list(self.cur)
                    if self.idx == 2 and self.cube_new is not None: self.cube_real = self.cube_new
                    self.idx += 1; self.t0 = time.time()
                    if self.idx >= len(self.seq): self.mode = 5
                else:
                    e = t * t * (3 - 2 * t)
                    self.cur = [s + (g - s) * e for s, g in zip(self.start, goal)]
            elif self.mode == 4:
                self.cur = [c + max(-3.0, min(3.0, t - c)) for c, t in zip(self.cur, self.target)]
                if time.time() - self.remote_t > 1.0: self.mode = 5
            self._push([int(round(c)) for c in self.cur], self.mode, 0, self.cube_real)
            time.sleep(0.02)


# ----------------------------------------------------------------------------
# Mesh helpers
# ----------------------------------------------------------------------------
ORANGE, GRAPH, STEEL, BLACK = (0.96, 0.43, 0.06), (0.11, 0.12, 0.14), (0.74, 0.77, 0.82), (0.03, 0.03, 0.035)
RES = 40

def cyl_x(x0, x1, r):
    return pv.Cylinder(center=((x0 + x1) / 2, 0, 0), direction=(1, 0, 0), radius=r, height=x1 - x0, resolution=RES)
def barrel(x, r, w, z=0.0):
    return pv.Cylinder(center=(x, 0, z), direction=(0, 1, 0), radius=r, height=w, resolution=RES)
def cyl_z(z0, z1, r, cx=0, cy=0):
    return pv.Cylinder(center=(cx, cy, (z0 + z1) / 2), direction=(0, 0, 1), radius=r, height=z1 - z0, resolution=RES)
def box(x0, x1, y0, y1, z0, z1):
    return pv.Box(bounds=(x0, x1, y0, y1, z0, z1))


# ----------------------------------------------------------------------------
# Application
# ----------------------------------------------------------------------------

class App:
    def __init__(self, link, size, demo):
        self.link, self.demo = link, demo
        self.W, self.H = size
        self.disp = np.array(link.snapshot()[0], float)
        self.trace = deque(maxlen=400)
        self.last_t = time.time()
        self.holding, self.frame_no = False, 0
        self.slider_busy, self.slider_sent, self.sliders, self.slider_vals = 0.0, 0.0, [], list(REST)
        self.sl_name, self.sl_val, self.sl_title = [], [], None
        self.cmd_btns, self.cmd_lbl, self.cmd_fn, self.cmd_title = [], [], [], None
        self.layout_size = None                       # window size the panels were last laid out for
        self.err_shown, self.fps, self.fps_t = False, 0.0, time.time()
        self.txt_cache = {}
        self.phys_state, self.phys_since, self.sync_t = ZA, time.time(), 0.0
        self.prev_mode = 5

        self.pl = pv.Plotter(window_size=size, title="Robot Arm - Digital Twin  [" + ("DEMO MODE" if demo else "REAL MODE") + "]")
        self._scene()
        self._arm()
        self._ui()
        self.apply(self.disp)

    # ------------------------------------------------------------------ scene
    def _scene(self):
        pl = self.pl
        pl.set_background("#05080d", top="#1d3047")
        pl.remove_all_lights()
        pl.add_light(pv.Light(position=(60, -50, 90), focal_point=(0, 0, 8), intensity=0.95, light_type="scene light"))
        pl.add_light(pv.Light(position=(-60, 50, 40), focal_point=(0, 0, 8), intensity=0.45, color=(0.7, 0.8, 1.0), light_type="scene light"))
        pl.add_light(pv.Light(position=(0, 0, 120), focal_point=(0, 0, 0), intensity=0.35, light_type="scene light"))
        pl.add_mesh(cyl_z(-0.6, 0, 46), color=(0.07, 0.08, 0.10), smooth_shading=True)
        grid = pv.Plane(center=(0, 0, 0.02), i_size=88, j_size=88, i_resolution=22, j_resolution=22)
        pl.add_mesh(grid, style="wireframe", color=(0.20, 0.28, 0.38), line_width=1, opacity=0.55)
        rim = pv.Polygon(center=(0, 0, 0.05), radius=46.2, normal=(0, 0, 1), n_sides=120, fill=False)
        pl.add_mesh(rim, color=(1.0, 0.5, 0.1), line_width=3, lighting=False)
        self.zone = {}
        for key, pose, col, label in ((ZA, A_POSE, (0.15, 0.5, 1.0), "ZONE A"), (ZB, B_POSE, (0.15, 0.9, 0.45), "ZONE B")):
            p = frames(pose)["tcp"]; self.zone[key] = p[:2].copy()
            pl.add_mesh(cyl_z(0.0, 0.12, 3.6, p[0], p[1]), color=col, opacity=0.85, lighting=False)
            ring = pv.Polygon(center=(p[0], p[1], 0.14), radius=3.9, normal=(0, 0, 1), n_sides=60, fill=False)
            pl.add_mesh(ring, color=col, line_width=3, lighting=False)
            t3d = pv.Text3D(label, depth=0.05); t3d.scale(1.1, inplace=True)
            t3d.translate((p[0], p[1] + (-5.8 if key == ZA else 5.8), 0.3), inplace=True)
            pl.add_mesh(t3d, color="white", lighting=False)
        pl.camera_position = [(50, -58, 38), (4, 0, 9), (0, 0, 1)]

    # -------------------------------------------------------------------- arm
    def _arm(self):
        pl, self.parts = self.pl, []
        def add(frame, mesh, color, shine=0.8, power=40):
            a = pl.add_mesh(mesh, color=color, smooth_shading=True, specular=shine, specular_power=power,
                            diffuse=0.85, ambient=0.18)
            self.parts.append((frame, a))
        add("turret", cyl_z(0, 2, 8.2), GRAPH)
        add("turret", cyl_z(2, 2.5, 8.5), STEEL)
        add("turret", cyl_z(2.5, 7, 5.4), ORANGE)
        add("turret", cyl_z(6.4, 6.9, 5.7), GRAPH)
        add("turret", box(-3.4, 3.4, -4.7, 4.7, 5.5, 10.9), ORANGE)
        add("turret", barrel(0, 3.5, 9.8, H0), GRAPH)
        add("turret", barrel(0, 1.8, 10.4, H0), STEEL)
        add("l1", cyl_x(1.0, L1 - 1.0, 2.3), ORANGE)
        for x in (3.0, L1 - 3.0): add("l1", cyl_x(x - 0.35, x + 0.35, 2.55), GRAPH)
        add("l1", barrel(L1, 3.0, 6.8), GRAPH)
        add("l1", barrel(L1, 1.5, 7.4), STEEL)
        add("l2", cyl_x(1.0, L2 - 1.0, 1.9), ORANGE)
        for x in (2.8, L2 - 2.8): add("l2", cyl_x(x - 0.3, x + 0.3, 2.15), GRAPH)
        add("l2", barrel(L2, 2.3, 5.4), GRAPH)
        add("l2", barrel(L2, 1.2, 6.0), STEEL)
        add("l3", cyl_x(0, 2.4, 1.7), STEEL)
        add("l3", cyl_x(1.2, 2.2, 2.0), GRAPH)
        add("l3", box(2.4, 4.3, -2.6, 2.6, -1.4, 1.4), GRAPH)
        add("l3", box(2.6, 4.1, -2.65, 2.65, -0.25, 0.25), ORANGE)
        add("fR", box(4.3, 7.2, -0.3, 0.3, -1.1, 1.1), STEEL)
        add("fR", box(5.0, 7.2, -0.45, -0.3, -0.9, 0.9), BLACK, 0.1)
        add("fL", box(4.3, 7.2, -0.3, 0.3, -1.1, 1.1), STEEL)
        add("fL", box(5.0, 7.2, 0.3, 0.45, -0.9, 0.9), BLACK, 0.1)
        self.cube = pl.add_mesh(pv.Cube(x_length=CUBE, y_length=CUBE, z_length=CUBE), color=(0.1, 0.85, 0.95),
                                specular=1.0, specular_power=80)
        self.obj_pos = np.array([self.zone[ZA][0], self.zone[ZA][1], CUBE / 2])
        self.obj_yaw = math.radians(A_POSE[0] - 90)
        self.tcp_marker = pl.add_mesh(pv.Sphere(radius=0.45), color=(1, 0.9, 0.2), lighting=False)
        self.trace_mesh = pv.PolyData(np.zeros((2, 3)))
        self.trace_mesh.lines = np.array([2, 0, 1])
        pl.add_mesh(self.trace_mesh, color=(1.0, 0.85, 0.15), line_width=3, lighting=False)

    def apply(self, angles, real=None):
        """angles = smoothed angles (drawing), real = latest raw telemetry (grasp logic)."""
        fk = frames(angles)
        real = angles if real is None else real
        fk_real = frames(real)
        tcp = fk["tcp"]
        if not self.holding and real[4] < GRIP_CLOSE and np.linalg.norm(fk_real["tcp"] - self.obj_pos) < 3.0:
            self.holding = True
        elif self.holding and real[4] > GRIP_OPEN:
            self.holding, self.obj_yaw = False, fk_real["yaw"]
        half_gap = 0.4 + (angles[4] / 180.0) * 2.8
        if self.holding:
            half_gap = max(half_gap, CUBE / 2 + 0.02)
            rot = fk["l3"].copy(); rot[:3, 3] = 0
            cube_matrix = Tm(*tcp) @ rot
            self.obj_pos = tcp.copy()
        else:
            self.obj_pos[2] = max(CUBE / 2, self.obj_pos[2] - 0.6)       # falls onto the table
            cube_matrix = Tm(*self.obj_pos) @ Rz(self.obj_yaw)
        wrist = fk["l3"]
        matrices = {"turret": fk["turret"], "l1": fk["l1"], "l2": fk["l2"], "l3": wrist,
             "fR": wrist @ Tm(0, half_gap + 0.3, 0), "fL": wrist @ Tm(0, -(half_gap + 0.3), 0)}
        for frame, actor in self.parts: actor.user_matrix = matrices[frame]
        self.cube.user_matrix = cube_matrix
        self.tcp_marker.user_matrix = Tm(*tcp)
        self.fk = fk
        return fk

    def physical_cube_state(self):
        if self.holding: return HELD
        for z in (ZA, ZB):
            if np.linalg.norm(self.obj_pos[:2] - self.zone[z]) < 5.0 and self.obj_pos[2] <= CUBE / 2 + 0.1:
                return z
        return UNKNOWN

    # --------------------------------------------------------------------- UI
    def _ui(self):
        pl = self.pl
        narrow = self.W < 1100
        self.alarm_txt = pl.add_text(" ", position=(self.W // 2 - 190, self.H - 60), font_size=18, color="#ff4040")
        self.help_txt = pl.add_text(
            "Mouse: rotate / zoom   |   sliders: move joints" if self.demo else
            "Mouse: rotate / zoom   |   sliders: move joints   |   HOME / PICK / PUT: Arduino (Proteus) buttons only",
            position=(14, 18), font_size=8, color="#7f8ea3", font="courier")
        self.hud_txt = pl.add_text("starting...", position="upper_left", font_size=9 if narrow else 10, color="#d7e3f4", font="courier")
        self.sl_title = pl.add_text("JOINT CONTROL", position=(int(SL_X0 * self.W), int(0.965 * self.H)),
                                    font_size=10, color="#ffa500", font="courier")
        for i, n in enumerate(NAMES):
            fy = SL_Y0 - i * SL_DY
            try:
                w = pl.add_slider_widget(lambda v, i=i: self._slider(i, v), [0, 180], value=90,
                                         pointa=(SL_X0, fy), pointb=(SL_X1, fy), interaction_event="always",
                                         color="#9fb3c8", slider_width=0.018, tube_width=0.005)
                rep = w.GetRepresentation()
                rep.ShowSliderLabelOff(); rep.SetTitleText("")           # we draw our own labels
                self.sliders.append(w)
            except Exception as ex:
                print("[warn] slider disabled:", ex); break
            self.sl_name.append(pl.add_text(n, position=(0, 0), font_size=10, color="#d7e3f4", font="courier"))
            self.sl_val.append(pl.add_text("90 deg", position=(0, 0), font_size=12, color="#4dd2ff", font="courier"))
        if self.demo:
            self.cmd_title = pl.add_text("DEMO COMMANDS", position=(0, 0),
                                         font_size=10, color="#ffa500", font="courier")
            for i, (name, what, col) in enumerate(CMD_BUTTONS):
                try:
                    w = pl.add_checkbox_button_widget(lambda state, i=i: self._press(i, state), value=False,
                                                      position=(10, 10), size=BTN_MIN_PX, border_size=4,
                                                      color_on=col, color_off=col, background_color="#0b1320")
                    self.cmd_btns.append(w)
                except Exception as ex:
                    print("[warn] command buttons disabled:", ex); break
                self.cmd_lbl.append(pl.add_text(name, position=(0, 0), font_size=14, color="#ffffff", font="courier"))
                self.cmd_fn.append(pl.add_text(what, position=(0, 0), font_size=8, color="#9fb3c8", font="courier"))
        self._layout_panels()

    def _press(self, i, state):
        """Demo only: an on-screen button acts like the matching Proteus push-button."""
        if not state:
            return
        name = CMD_BUTTONS[i][0]
        self.link.send(name)
        try: self.cmd_btns[i].GetRepresentation().SetState(0)       # momentary button: pops back up
        except Exception: pass

    @staticmethod
    def _put(actor, x, y, align="left"):
        """Place a text in NORMALISED window coordinates (0..1), so it follows every resize / maximise."""
        coord = actor.GetPositionCoordinate()
        coord.SetCoordinateSystemToNormalizedViewport()
        coord.SetValue(x, y)
        prop = actor.GetTextProperty()
        {"left": prop.SetJustificationToLeft, "right": prop.SetJustificationToRight,
         "center": prop.SetJustificationToCentered}[align]()

    def _layout_panels(self):
        """(Re)place the slider texts, the demo buttons and the alarm text for the CURRENT window size."""
        W, H = self.pl.render_window.GetSize()
        if W < 2 or H < 2:
            return
        px, py = 1.0 / W, 1.0 / H                      # one pixel in normalised units
        for i in range(len(self.sl_name)):
            fy = SL_Y0 - i * SL_DY
            self._put(self.sl_name[i], SL_X0, fy + 14 * py)
            self._put(self.sl_val[i], SL_X1, fy + 14 * py, "right")
        if self.sl_title is not None: self._put(self.sl_title, SL_X0, 0.965)
        # demo buttons: bottom-right corner, name above each button, short description below it
        size = int(max(BTN_MIN_PX, min(BTN_MAX_PX, BTN_HEIGHT_FRAC * H)))
        by = max(40, int(BTN_BOTTOM_FRAC * H))
        cell = (BTN_X1 - BTN_X0) * W / len(CMD_BUTTONS)
        if self.cmd_title is not None: self._put(self.cmd_title, BTN_X0, (by + size + 44) * py)
        for i, w in enumerate(self.cmd_btns):
            bx = int(BTN_X0 * W + i * cell)
            try: w.GetRepresentation().PlaceWidget((bx, bx + size, by, by + size, 0, 0))
            except Exception: pass
            self._put(self.cmd_lbl[i], bx * px, (by + size + 12) * py)
            self._put(self.cmd_fn[i], bx * px, (by - 22) * py)
        self._put(self.alarm_txt, 0.5, 1 - 60 * py, "center")

    def _bind_keys(self):
        """No keyboard commands. Only disable VTK's own letter shortcuts (w/s wireframe, r reset, p pick, e/q exit ...)."""
        try:
            self.pl.iren.interactor.RemoveObservers("CharEvent")
        except Exception:
            pass

    def _settext(self, key, actor, txt, corner=None):
        if self.txt_cache.get(key) == txt: return
        self.txt_cache[key] = txt
        try:
            if corner is None: actor.input = txt
            else: actor.SetText(corner, txt)
        except Exception:
            pass

    def _slider(self, i, v):
        if abs(float(v) - self.slider_vals[i]) < 0.5:      # ignore start-up callback / no change
            return
        self.slider_vals[i] = float(v)
        self.slider_busy = self.slider_sent = time.time()
        self.slider_busy += SLIDER_HOLD_S
        self.link.send("SET " + ",".join(str(int(round(x))) for x in self.slider_vals))

    def hud(self):
        angles, mode, alarm, rate, live = self.link.snapshot()
        fk = self.fk
        rows = []
        for i, n in enumerate(NAMES):
            pct = int(round(angles[i] / 180 * 100)); bar = "#" * (pct // 5) + "-" * (20 - pct // 5)
            rows.append(f" {n:<9}{angles[i]:>4} deg [{bar}] {pct:>3}%")
        obj = {HELD: "GRIPPED", ZA: "on table (zone A)", ZB: "on table (zone B)"}.get(self.phys_state, "on table (elsewhere)")
        txt = ("  ROBOT ARM // DIGITAL TWIN\n"
               "  --------------------------------------------\n"
               f"  RUN   {'DEMO MODE (software simulation, no Proteus)' if self.demo else 'REAL MODE (Proteus / Arduino)'}\n"
               f"  LINK  {'ONLINE ' if live else 'OFFLINE'}  {self.link.port}   {rate:>2} pkt/s   {self.fps:4.0f} fps\n"
               f"  MODE  {MODES[mode] if 0 <= mode < len(MODES) else mode}\n"
               f"  SAFETY {'!! FLOOR BLOCK !!' if alarm else 'OK'}\n\n"
               + "\n".join(rows) + "\n\n"
               f"  TCP  X {fk['tcp'][0]:+6.1f}  Y {fk['tcp'][1]:+6.1f}  Z {fk['tcp'][2]:5.1f} cm\n"
               f"  CUBE  {obj}\n")
        self._settext("hud", self.hud_txt, txt, corner=2)
        self._settext("alarm", self.alarm_txt, "!!  FLOOR COLLISION BLOCKED  !!" if alarm else " ")
        for i in range(len(self.sl_val)):
            self._settext(f"sv{i}", self.sl_val[i], f"{angles[i]:>3} deg")

    def _clear_trace(self):
        """Erase the yellow path (also from the screen) - a new path starts from the current position."""
        self.trace.clear()
        self.trace_mesh.points = np.zeros((2, 3))
        self.trace_mesh.lines = np.array([2, 0, 1])

    # ------------------------------------------------------------------- loop
    def tick(self):
        try:
            self._tick()
        except Exception:                             # never spam the terminal
            if not self.err_shown:
                import traceback; traceback.print_exc()
                self.err_shown = True

    def _tick(self):
        angles, mode, alarm, rate, live = self.link.snapshot()
        now = time.time()
        dt = min(0.2, now - self.last_t); self.last_t = now
        self.disp += (np.array(angles, float) - self.disp) * (1 - math.exp(-dt / 0.06))
        fk = self.apply(self.disp, angles)

        # keep the firmware's idea of where the cube is in sync with what is really on the table
        cube_seen = self.physical_cube_state()
        if cube_seen != self.phys_state: self.phys_state, self.phys_since = cube_seen, now
        if (mode in (0, 4, 5) and cube_seen != self.link.cube and now - self.phys_since > 0.8 and now - self.sync_t > 1.0):
            self.link.send(f"CUBE {cube_seen}"); self.sync_t = now

        if mode == 1 and self.prev_mode != 1:          # HOME started (from the Proteus button)
            self._clear_trace()
        self.prev_mode = mode
        if mode != 1 and (not self.trace or np.linalg.norm(fk["tcp"] - self.trace[-1]) > 0.2):
            self.trace.append(fk["tcp"].copy())         # no drawing while homing: the new path starts at home
        if len(self.trace) >= 2 and self.frame_no % 2 == 0:
            pts = np.array(self.trace); self.trace_mesh.points = pts
            self.trace_mesh.lines = np.hstack([[len(pts)], np.arange(len(pts))])
        if mode in (1, 2, 3):                          # an auto sequence started (HOME/PICK/PUT) -> sliders let go
            self.slider_busy = 0.0
        elif now < self.slider_busy and now - self.slider_sent > SLIDER_RESEND_S:
            self.link.send("SET " + ",".join(str(int(round(x))) for x in self.slider_vals))   # repeat: firmware watchdog = 1 s
            self.slider_sent = now
        if self.sliders and now > self.slider_busy:   # keep sliders in sync with the arm (only if changed)
            for i, w in enumerate(self.sliders):
                try:
                    rep = w.GetRepresentation()
                    if abs(rep.GetValue() - angles[i]) >= 1:
                        rep.SetValue(float(angles[i])); self.slider_vals[i] = float(angles[i])
                except Exception: pass
        self.frame_no += 1
        if self.frame_no % 15 == 0:
            self.fps = 15 / max(1e-3, now - self.fps_t); self.fps_t = now
        if self.frame_no % 4 == 0: self.hud()
        size = tuple(self.pl.render_window.GetSize())
        if size != self.layout_size:                  # window resized / maximised -> re-layout
            self.layout_size = size; self._layout_panels()
        self.pl.render()

    def _closed(self):
        return getattr(self.pl, "_closed", False) or self.pl.render_window is None

    def run(self):
        self.pl.show(interactive_update=True, auto_close=False)      # open window, do not block
        self._bind_keys()
        self.hud()
        print(("[main] DEMO MODE - use the on-screen HOME / PICK / PUT buttons." if self.demo else
               "[main] REAL MODE - trigger HOME / PICK / PUT from the Proteus buttons."))
        try:
            while not self._closed():
                t0 = time.time()
                self.tick()
                try:
                    self.pl.update(stime=1, force_redraw=False)       # process mouse / keyboard events
                except Exception:
                    break
                time.sleep(max(0.0, 1 / 60 - (time.time() - t0)))
        except KeyboardInterrupt:
            pass
        finally:
            self.link.close()
            try: self.pl.close()
            except Exception: pass


def quiet_vtk():
    """Hide the (harmless) OpenGL shader warnings some graphics drivers print."""
    try:
        from vtkmodules.vtkCommonCore import vtkLogger, vtkObject
        vtkObject.GlobalWarningDisplayOff()
        vtkLogger.SetStderrVerbosity(vtkLogger.VERBOSITY_OFF)
    except Exception:
        pass
    logging.getLogger().setLevel(logging.CRITICAL)


def main():
    ap = argparse.ArgumentParser(description="Robot arm 3D digital twin")
    ap.add_argument("--port", default="COM2", help="serial port Python reads from (default COM2)")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--demo", action="store_true", help="no Arduino/Proteus: emulate the firmware in Python")
    ap.add_argument("--size", default="1280x760")
    ap.add_argument("--verbose", action="store_true", help="show VTK / OpenGL warnings")
    o = ap.parse_args()
    if not o.verbose: quiet_vtk()
    w, h = (int(v) for v in o.size.lower().split("x"))
    if o.demo:
        link = DemoLink()
    else:
        if serial is None: sys.exit("pyserial missing:  pip install pyserial")
        link = SerialLink(o.port, o.baud)
    App(link, (w, h), o.demo).run()

if __name__ == "__main__":
    main()