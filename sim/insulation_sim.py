#!/usr/bin/env python3
"""G1 (29 DoF + Inspire RH56DFQ or Dex3 hands) at the event mock-up, with physics, in MuJoCo.

Inspire: Unitree's G1 + Inspire DFQ URDF (unitree_ros). Dex3: xr_teleoperate's model. Scene = configs/task.yaml
`scene` (measured 27 Nov): two stacked closed timber elements on a plinth, the top one (rim 81 cm,
inner 121 x 51.8 x 11.7 cm, long side facing the robot) gets a brown glass-wool batt cut to the inner size. The pelvis is fixed in the standing pose and legs + waist are held there,
which is what Unitree's balance controller does while we teleoperate the arms. Arms and
hands are driven like the real robot: joint PD + gravity compensation, torques on motors.

The batt is a soft body (FEM) sitting in the bay (flush with the rim at the configured thickness); the demo
presses it with both palms wherever the arms can reach.

  conda activate g1sim
  python sim/insulation_sim.py                       # viewer + scripted two-palm press demo
  python sim/insulation_sim.py --rigid-batt          # faster: batt as a rigid box
  python sim/insulation_sim.py --hand dex3           # hand override (default: robot.ee in configs/task.yaml)
  python sim/insulation_sim.py --idle                # just hold the standing pose
  python sim/insulation_sim.py --headless --snapshot results/sim_frames
        # no viewer; renders a top-down RGB-D camera before and after pressing (png + depth npy)

Not modelled: balance (pelvis is fixed), real Dex3 hand dynamics, batt-stud friction fit.
"""
import argparse
import json
import re
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reach_check as rc  # noqa: E402  (scene geometry + arm IK)

REPO = Path(__file__).resolve().parent.parent
LEG = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]
WAIST = ["waist_yaw", "waist_roll", "waist_pitch"]
HAND = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]
# PD gains roughly as xr_teleoperate uses on the real G1 (robot_arm.py / robot_hand_unitree.py)
KP = {"leg": 300.0, "waist": 300.0, "shoulder": 80.0, "elbow": 80.0, "wrist": 40.0, "hand": 5.0, "base": 4000.0, "yaw": 300.0}
KD = {"leg": 5.0, "waist": 5.0, "shoulder": 3.0, "elbow": 3.0, "wrist": 1.5, "hand": 0.2, "base": 700.0, "yaw": 60.0}
TOP_CAM_RES = (640, 480)
INSPIRE_URDF = (Path(rc._PATHS["unitree_ros"]).expanduser() /
                "robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf")
# Per-hand pressing geometry, in the wrist_yaw_link frame (x = towards the fingers).
#   ee:     point the IK puts over the press spot
#   normal: the hand face that presses (points down while pressing)
#   half:   distance from the hand's centre line to that face
# Dex3: the thumb sits on the palm side and sticks ~6 cm out of it, so a palm-down press lands on the
#   thumb; the back of the hand is flat, so Dex3 presses with that.
# Inspire RH56DFQ (Unitree's G1 + Inspire DFQ URDF): fingers straight and level with the palm when
#   open, thumb only ~1 cm proud of the palm face -> presses palm-down, aimed at the palm centre.
HANDS = {
    "dex3": {"ee": np.array([0.05, 0, 0]), "half": 0.046,
             "normal": {"left": np.array([0, 1.0, 0]), "right": np.array([0, -1.0, 0])}},
    "inspire": {"ee": np.array([0.11, 0, 0]), "half": 0.035,
                "normal": {"left": np.array([0, -1.0, 0]), "right": np.array([0, 1.0, 0])}},
}
PALM_HALF = 0.046      # set by use_hand()


def use_hand(hand):
    """Point reach_check's IK (arm kinematics are identical for both hands) at this hand's press face."""
    global PALM_HALF
    h = HANDS[hand]
    rc.EE_OFFSET = h["ee"]
    rc.PALM_NORMAL = h["normal"]
    PALM_HALF = h["half"]


def hand_from_cfg(cfg):
    return "inspire" if cfg["robot"]["ee"].startswith("inspire") else "dex3"


def is_hand_joint(name):
    return "_hand_" in name or name.startswith(("L_", "R_"))


HOVER_ABOVE_BATT = 0.06
PRESS_BELOW_STUDS = 0.03   # aim the hand 3 cm below the timber rim (arm PD gives way, batt pushes back)
# The elbows drop onto the near frame member when reaching into the bay; the IK keeps them
# this far above the rim (the arm's spare DoF), else the press spot counts as out of reach.
ELBOW_CLEARANCE = 0.04


# ------------------------------------------------------------------ scene XML
def robot_xml_dex3(pelvis_z):
    """xr_teleoperate's G1 29-DoF + Dex3 MJCF, with the floating base removed (pelvis fixed)."""
    src = rc.MODEL.read_text()
    src = src.replace('meshdir="meshes"', f'meshdir="{rc.MODEL.parent / "meshes"}"')
    src = re.sub(r'\s*<joint name="floating_base_joint"[^>]*/>', "", src)
    return src.replace('<body name="pelvis" pos="0 0 0.793">', f'<body name="pelvis" pos="0 0 {pelvis_z:.4f}">')


def robot_xml_inspire(pelvis_z, with_base=False):
    """Unitree's G1 29-DoF + Inspire DFQ URDF (unitree_ros). MuJoCo fixes the URDF root (pelvis) to the
    world and turns the finger <mimic> joints into equality constraints; we lift it to standing height
    and add torque motors (the URDF has none): 29 body joints + 6 driven joints per hand."""
    if not INSPIRE_URDF.exists():
        sys.exit(f"missing {INSPIRE_URDF}. Get it with (see README.md):\n  git clone --depth 1 --filter=blob:none --sparse "
                 "https://github.com/unitreerobotics/unitree_ros.git ~/Documents/unitree_ros_g1\n"
                 "  cd ~/Documents/unitree_ros_g1 && git sparse-checkout set robots/g1_description")
    spec = mujoco.MjSpec.from_file(str(INSPIRE_URDF))
    spec.meshdir = str(INSPIRE_URDF.parent) + "/"
    for b in spec.worldbody.bodies:
        b.pos = [b.pos[0], b.pos[1], b.pos[2] + pelvis_z]
    for g in spec.worldbody.geoms:
        g.pos = [g.pos[0], g.pos[1], g.pos[2] + pelvis_z]
    if with_base:   # the sim's "walking": the whole robot slides forward/back (x), sideways (y) and turns (yaw about z)
        for name, jtype, axis in (("base_x", mujoco.mjtJoint.mjJNT_SLIDE, [1.0, 0.0, 0.0]),
                                  ("base_y", mujoco.mjtJoint.mjJNT_SLIDE, [0.0, 1.0, 0.0]),
                                  ("base_yaw", mujoco.mjtJoint.mjJNT_HINGE, [0.0, 0.0, 1.0])):
            j = spec.worldbody.bodies[0].add_joint()
            j.name, j.type, j.axis = name, jtype, axis
    m = spec.compile()
    followers = {m.joint(m.eq_obj1id[i]).name for i in range(m.neq)}
    for j in range(m.njnt):
        name = m.joint(j).name
        if name not in followers:
            act = spec.add_actuator()
            act.name, act.target, act.trntype = name, name, mujoco.mjtTrn.mjTRN_JOINT
    return spec.to_xml()


def build_xml(sc, pelvis_z, rigid_batt=False, hand="dex3", with_base=False):
    """Robot XML (fixed base) + collidable table/wall/bay + batt + cameras, as one MJCF string."""
    src = robot_xml_inspire(pelvis_z, with_base) if hand == "inspire" else robot_xml_dex3(pelvis_z)
    # Real motors have rotor inertia; the models have armature=0 and damping=0, which makes joint PD
    # on the light wrist/finger links unstable. Add realistic values (G1 arm motors ~0.01-0.03 kg m^2).
    def joint_dyn(mm):
        name = mm.group(1)
        arm, damp = ((0.003, 0.05) if is_hand_joint(name) else (0.01, 0.2) if "wrist" in name else (0.03, 0.5))
        return f'<joint name="{name}" armature="{arm}" damping="{damp}"'
    src = re.sub(r'<joint name="([A-Za-z_0-9]+_joint)"', joint_dyn, src)
    # No robot self-collision (coarse collision shapes grind at pelvis/hip, wrists, fingers):
    # robot geoms contype=2 conaffinity=1, scene geoms contype=1 conaffinity=3 -> robot<->scene only.
    first_wb_end = src.index("</worldbody>")
    robot, rest = src[:first_wb_end], src[first_wb_end:]
    robot = re.sub(r'<geom (?![^>]*contype)', '<geom contype="2" conaffinity="1" ', robot)
    src = robot + rest
    integ = "implicitfast" if rigid_batt else "discrete"   # MuJoCo 3.17: flex elasticity needs 'discrete'
    opt = f'<option timestep="0.002" integrator="{integ}"/>'
    src = re.sub(r"<option[^>]*/>", opt, src, count=1) if "<option" in src else \
        re.sub(r"(<mujoco[^>]*>)", lambda mm: mm.group(1) + "\n  " + opt, src, count=1)

    g = rc.geometry(sc)
    floor, x0 = g["floor_z"], g["bay_x0"]
    BL, BW = sc["bay_length"], sc["bay_width"]                  # clear bay: depth (x) x left-right (y)

    def box(name, c, h, rgba, extra=""):
        if not isinstance(rgba, str):
            rgba = " ".join(f"{v:g}" for v in rgba)
        return (f'<geom name="{name}" type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" '
                f'size="{h[0]:.4f} {h[1]:.4f} {h[2]:.4f}" rgba="{rgba}" friction="0.8 0.02 0.001" '
                f'contype="1" conaffinity="3" {extra}/>')

    geoms = ['<geom name="floor" type="plane" size="4 4 0.05" rgba="0.75 0.45 0.35 1" contype="0" conaffinity="0"/>']
    geoms += [box(name, c, h, rgba) for name, c, h, rgba in rc.element_boxes(sc)]

    sy = g["shift_y"]
    # Batt: brown glass wool, cut to the clear inner size of the bay (BW along the bay's long axis, BL across it, bt thick).
    # lying: seated in the bay on the board. upright (pick-and-place start): outside the bay, standing on its short end on
    # the floor next to the table, its big face towards the robot (as in the event photos).
    # Soft body: compressive modulus ~2.5 kPa (stiffer/lighter values make the FEM blow up at this timestep).
    upright = sc.get("batt_start") == "upright"
    bt, over = sc["batt_thickness"], sc.get("batt_oversize", 0.0)
    b_mass, b_young = sc["batt_mass"], sc["batt_young"]
    wool = "0.55 0.42 0.30 1"
    px, py = sc.get("pickup_x", 0.0), sc.get("pickup_y", 0.0)
    ox, oy, oz = sc.get("batt_dx", 0.0), sc.get("batt_dy", 0.0), sc.get("batt_dz", 0.0)   # loosely placed: offset, dropped from dz
    if upright:   # the floor must hold the batt (and nothing else: the pinned robot does not touch it)
        geoms[0] = ('<geom name="floor" type="plane" size="4 4 0.05" rgba="0.75 0.45 0.35 1" contype="0" conaffinity="1" '
                    'friction="1 0.02 0.001"/>')
    if rigid_batt:
        hl, hw_ = (BL + over) / 2 - 0.005, (BW + over) / 2 - 0.005
        if upright and sc.get("pickup_orientation", "facing") == "sagittal":
            half = [hl, bt / 2, hw_]                                # x: 51.8 cm (away from the robot), y: thickness, z: 121 cm
            c = [px, py, hw_ + 0.002]
        elif upright:
            half = [bt / 2, hl, hw_]                                # x: thickness, y: 51.8 cm, z: 121 cm
            c = [px, py, hw_ + 0.002]
        else:
            half = [hl, hw_, bt / 2]                                # x: 51.8 cm, y: 121 cm, z: thickness
            c = [x0 + BL / 2 + ox, sy + oy, floor + bt / 2 + oz]
        batt = box("batt", [0, 0, 0], half, wool, f'mass="{b_mass}"').replace('friction="0.8 0.02 0.001"', 'friction="1.0 0.02 0.001"')
        batt = f'<body name="batt" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}"><freejoint/>' + batt + "</body>"
    else:
        # The flex collides through spheres (radius r) at its grid points: r must be about half the grid
        # spacing or a hand slips between them. They must also start clear of board and frame (4 mm/side).
        r, gap, pitch = 0.025, 0.004, 0.055           # sphere radius, clearance to frame, grid pitch (> 2r)
        if upright:
            span = (bt - 2 * r, BL + over - 2 * r - 2 * gap, BW + over - 2 * r - 2 * gap)
            c = [px, py, r + 0.001 + span[2] / 2]
        else:
            z_lo, z_hi = floor + r + 0.001, floor + bt - r                 # board top + radius .. top surface
            span = (BL + over - 2 * r - 2 * gap, BW + over - 2 * r - 2 * gap, z_hi - z_lo)
            c = [x0 + BL / 2 + ox, sy + oy, (z_lo + z_hi) / 2 + oz]
        # MuJoCo needs grid spacing > sphere diameter: thin axes get 2-3 layers
        n = [max(2, min(3 if k == (0 if upright else 2) else 99, int(span[k] / (2 * r + 0.002)) + 1)) if k == (0 if upright else 2)
             else max(2, int(span[k] / pitch) + 1) for k in range(3)]
        sp = [span[k] / (n[k] - 1) for k in range(3)]
        batt = f'''
    <flexcomp name="batt" type="grid" dim="3" count="{n[0]} {n[1]} {n[2]}"
              spacing="{sp[0]:.4f} {sp[1]:.4f} {sp[2]:.4f}" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}"
              radius="{r}" rgba="{wool}" mass="{b_mass}">
      <contact condim="3" solref="0.01 1" solimp=".95 .99 .0001" selfcollide="none" friction="1.0"
               contype="1" conaffinity="3"/>
      <edge damping="1"/>
      <elasticity young="{b_young}" poisson="0.2" damping="0.02"/>
    </flexcomp>'''

    cam_h = g["surface_z"] + 1.0
    cams = (f'<camera name="top" pos="{x0 + BL / 2:.3f} {sy:.3f} {cam_h:.3f}" xyaxes="0 -1 0 1 0 0" fovy="58"/>'
            f'<camera name="overview" pos="-0.9 -1.3 1.7" xyaxes="0.82 -0.57 0 0.3 0.43 0.85" fovy="50"/>')
    scene = "\n    ".join(geoms) + batt + "\n    " + cams + '\n    <light pos="0.6 0 2.5" dir="0 0 -1" directional="true"/>'
    # put scene into the LAST worldbody (the model's scene section)
    i = src.rindex("</worldbody>")
    return src[:i] + "    " + scene + "\n  " + src[i:]


# ------------------------------------------------------------------ control
class Controller:
    def __init__(self, m, d, home_qpos_kin, kin_robot):
        self.m, self.d = m, d
        self.idx = {}  # joint name -> (qpos adr, dof adr, actuator id, kp, kd)
        for a in range(m.nu):
            j = m.actuator_trnid[a, 0]
            name = m.joint(j).name
            grp = ("yaw" if name == "base_yaw" else "base" if name.startswith("base_") else
                   "leg" if any(k in name for k in LEG) else "waist" if "waist" in name else
                   "hand" if is_hand_joint(name) else "wrist" if "wrist" in name else
                   "elbow" if "elbow" in name else "shoulder")
            self.idx[name] = (m.jnt_qposadr[j], m.jnt_dofadr[j], a, KP[grp], KD[grp])
        self.target = {n: 0.0 for n in self.idx}
        # standing pose + arm home from the kinematic model used for IK
        km = kin_robot.m
        for n in self.target:     # body/arm joints from the IK model; hand joints start open (0)
            self.target[n] = 0.0 if (is_hand_joint(n) or n.startswith("base_")) else float(home_qpos_kin[km.joint(n).qposadr[0]])
        for n, (qa, *_rest) in self.idx.items():
            d.qpos[qa] = self.target[n]
        mujoco.mj_forward(m, d)

    def set_arm(self, side, q7):
        for j, v in zip(rc.ARM_JOINTS, q7):
            self.target[f"{side}_{j}_joint"] = float(v)

    def arm(self, side):
        return np.array([self.target[f"{side}_{j}_joint"] for j in rc.ARM_JOINTS])

    def apply(self):
        d = self.d
        for n, (qa, va, a, kp, kd) in self.idx.items():
            d.ctrl[a] = kp * (self.target[n] - d.qpos[qa]) - kd * d.qvel[va] + d.qfrc_bias[va]


def ik_elbow_clear(kin, side, target, z_min, seeds=6, iters=250, q_init=None):
    """Like reach_check's IK (hand point + back-of-hand down), plus: elbow at least z_min high
    (one extra task row, active only while violated). Returns (ok, q, pos_err, ang_err, elbow_z)."""
    m, d = kin.m, kin.d
    qa, va, lim = kin.q_adr[side], kin.v_adr[side], kin.lim[side]
    eb = m.body(f"{side}_elbow_link").id
    normal = np.array([0, 0, -1.0])
    rng = np.random.default_rng(1)
    jp, jr, je = np.zeros((3, m.nv)), np.zeros((3, m.nv)), np.zeros((3, m.nv))
    best = (False, None, np.inf, np.inf, 0.0)
    starts = ([q_init] if q_init is not None else []) + [kin.home[qa]] + \
        [rng.uniform(lim[:, 0], lim[:, 1]) * 0.6 for _ in range(seeds - 1)]
    for q0 in starts:
        d.qpos[:] = kin.home
        d.qpos[qa] = q0
        for _ in range(iters):
            mujoco.mj_kinematics(m, d)
            p, n = kin.ee(side)
            ep, er = target - p, np.cross(n, normal)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jac(m, d, jp, jr, p, kin.wrist[side])
            rows, errs = [jp[:, va], 0.3 * jr[:, va]], [ep, 0.3 * er]
            ez = d.xpos[eb][2]
            if ez < z_min + 0.005:
                mujoco.mj_jac(m, d, je, None, d.xpos[eb], eb)
                rows.append(je[2:3, va]); errs.append(np.array([z_min + 0.01 - ez]))
            J, e = np.vstack(rows), np.concatenate(errs)
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(len(e)), e)
            d.qpos[qa] = np.clip(d.qpos[qa] + np.clip(dq, -0.2, 0.2), lim[:, 0], lim[:, 1])
        mujoco.mj_kinematics(m, d)
        p, n = kin.ee(side)
        pe, ae = np.linalg.norm(target - p), np.arccos(np.clip(n @ normal, -1, 1))
        ez = d.xpos[eb][2]
        ok = pe < rc.POS_TOL and ae < rc.ANG_TOL and ez >= z_min - 0.003
        score = pe + 0.1 * ae + max(0.0, z_min - ez)
        if ok or score < best[2] + 0.1 * best[3] + max(0.0, z_min - best[4]):
            best = (ok, d.qpos[qa].copy(), pe, ae, ez)
        if ok:
            break
    return best


def ready_pose(kin, sc):
    """Arms raised in front of the chest, palms down, clear above the table/wall."""
    g = rc.geometry(sc)
    z = g["floor_z"] + sc["batt_thickness"] + 0.16 + PALM_HALF
    q = {}
    for side, y in (("left", 0.20), ("right", -0.20)):
        ok, qq, pe, _, _ = ik_elbow_clear(kin, side, np.array([0.16, y, z]), g["surface_z"] + ELBOW_CLEARANCE)
        q[side] = qq if ok or pe < 0.03 else kin.home[kin.q_adr[side]]
    return q["left"], q["right"]


def press_plan(kin, sc):
    """Waypoints (left q7, right q7, seconds) for two-palm presses at reachable spots."""
    g = rc.geometry(sc)
    batt_top = g["floor_z"] + sc["batt_thickness"]
    hover = batt_top + HOVER_ABOVE_BATT + PALM_HALF            # ee (hand centre line) heights
    press = g["surface_z"] - PRESS_BELOW_STUDS + PALM_HALF
    elbow_min = g["surface_z"] + ELBOW_CLEARANCE     # keep elbows above the near frame member
    rl, rr = ready_pose(kin, sc)
    plan = [(rl, rr, 1.0, "ready")]
    # (depth into bay, half-spread); unreachable ones are skipped. Closer than ~10 cm the wrists land on the
    # near timber (Inspire palm centre is 11 cm ahead of the wrist), so the rows start at 12 cm.
    spots = [(0.12, 0.10), (0.12, 0.22), (0.12, 0.32), (0.16, 0.10), (0.16, 0.24)]
    prev = {"left": rl, "right": rr}
    for depth, spread in spots:
        x = g["bay_x0"] + depth
        qs = {}
        for name, z in (("hover", hover), ("press", press)):
            ql = ik_elbow_clear(kin, "left", np.array([x, spread, z]), elbow_min, q_init=prev["left"])
            qr = ik_elbow_clear(kin, "right", np.array([x, -spread, z]), elbow_min, q_init=prev["right"])
            if not (ql[0] and qr[0]):
                qs = None
                break
            qs[name] = (ql[1], qr[1])
            prev = {"left": ql[1], "right": qr[1]}
        if qs is None:
            print(f"  skip spot {depth:.2f} m into bay, palms {2 * spread:.2f} m apart: out of reach")
            continue
        tag = f"{depth:.2f}m/{2 * spread:.2f}m"
        plan += [(*qs["hover"], 1.2, f"hover {tag}"), (*qs["press"], 1.0, f"press {tag}"),
                 (*qs["press"], 0.8, "hold"), (*qs["hover"], 0.8, "lift")]
    plan.append((rl, rr, 1.2, "retract"))
    return plan


def min_jerk(s):
    return 10 * s**3 - 15 * s**4 + 6 * s**5


# ------------------------------------------------------------------ camera
def render_top(m, d, out, stem, sc):
    W, H = TOP_CAM_RES
    r = mujoco.Renderer(m, H, W)
    r.update_scene(d, camera="top")
    rgb = r.render().copy()
    r.enable_depth_rendering()
    r.update_scene(d, camera="top")
    depth_m = r.render().copy()
    r.close()
    cam = m.camera("top")
    f = (H / 2) / np.tan(np.deg2rad(m.cam_fovy[cam.id]) / 2)
    K = {"fx": float(f), "fy": float(f), "cx": W / 2, "cy": H / 2}
    out.mkdir(parents=True, exist_ok=True)
    from PIL import Image
    Image.fromarray(rgb).save(out / f"{stem}_rgb.png")   # RGB png
    np.save(out / f"{stem}_depth_mm.npy", (depth_m * 1000).astype(np.float32))
    (out / f"{stem}_intrinsics.json").write_text(json.dumps(K))
    # bay corners (TL,TR,BR,BL in the image) projected from world, for calibrate_bay --corners
    g = rc.geometry(sc)
    x0, x1, hw, z = g["bay_x0"], g["bay_x0"] + sc["bay_length"], sc["bay_width"] / 2, g["surface_z"]
    R = d.cam_xmat[cam.id].reshape(3, 3)
    p = d.cam_xpos[cam.id]
    pts = []
    for X in ([x1, hw, z], [x1, -hw, z], [x0, -hw, z], [x0, hw, z]):
        c = R.T @ (np.array(X) - p)             # camera frame: x right, y up, -z forward (OpenGL)
        u = K["cx"] + f * c[0] / -c[2]
        v = K["cy"] - f * c[1] / -c[2]
        pts.append(f"{u:.0f},{v:.0f}")
    corners = ";".join(pts)
    (out / "corners.txt").write_text(corners + "\n")
    return corners


# ------------------------------------------------------------------ main
def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    sc = dict(cfg["scene"])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hand", choices=["dex3", "inspire"], default=None,
                    help="default: from robot.ee in configs/task.yaml (inspire_* -> inspire)")
    ap.add_argument("--rigid-batt", action="store_true")
    ap.add_argument("--idle", action="store_true", help="hold the standing pose, no demo")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--snapshot", default=None, help="dir for top-camera RGB-D frames (headless)")
    ap.add_argument("--loops", type=int, default=0, help="demo repetitions (0 = forever in viewer)")
    ap.add_argument("--diag", action="store_true", help="print tracking error / palm force at each press")
    a = ap.parse_args()

    hand = a.hand or hand_from_cfg(cfg)
    use_hand(hand)
    # kinematic model (free base) for IK and the stance height; arm kinematics are the same for both hands
    kin = rc.Robot(rc.build_scene(sc).compile())
    xml = build_xml(sc, kin.pelvis_z, a.rigid_batt, hand)
    (REPO / "sim" / "_last_scene.xml").write_text(xml)   # for debugging in `python -m mujoco.viewer`
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    ctl = Controller(m, d, kin.home, kin)
    rl, rr = ready_pose(kin, sc)
    ctl.set_arm("left", rl); ctl.set_arm("right", rr)
    for side in rc.SIDES:
        for j in rc.ARM_JOINTS:
            n = f"{side}_{j}_joint"; d.qpos[ctl.idx[n][0]] = ctl.target[n]
    mujoco.mj_forward(m, d)
    print(f"hand: {hand} | model: {m.nq} dof, {m.nu} motors, {m.neq} finger couplings, "
          f"{m.nflex} flex bodies, timestep {m.opt.timestep}s")

    plan = [] if a.idle else press_plan(kin, sc)
    if plan:
        print("press plan:", " -> ".join(p[3] for p in plan))

    state = {"i": 0, "t0": 0.0, "from": (ctl.arm("left"), ctl.arm("right")), "loops": 0}
    if a.headless:
        state["t0"] = 1.0       # headless settles for 1 s first
    wid = {sd: m.body(f"{sd}_wrist_yaw_link").id for sd in rc.SIDES}
    f6 = np.zeros(6)

    def kin_ee(side):   # hand centre point (same definition as the IK) in the physics model
        b = d.body(wid[side])
        R = b.xmat.reshape(3, 3)
        return b.xpos + R @ rc.EE_OFFSET, R @ rc.PALM_NORMAL[side]

    def report(name):
        err = max(np.abs(ctl.arm(sd) - d.qpos[[ctl.idx[f"{sd}_{j}_joint"][0] for j in rc.ARM_JOINTS]]).max()
                  for sd in rc.SIDES)
        force = {"batt": 0.0, "timber": 0.0}
        for c in range(d.ncon):
            con = d.contact[c]
            gids = [gid for gid in con.geom if gid >= 0]
            bodies = [m.body(m.geom_bodyid[gid]).name for gid in gids]
            if any("hand" in b or "wrist" in b or b.startswith(("L_", "R_")) for b in bodies):
                mujoco.mj_contactForce(m, d, c, f6)
                is_batt = (con.flex >= 0).any() or any("batt" in m.geom(gid).name for gid in gids)
                force["batt" if is_batt else "timber"] += abs(f6[0])
        top = ""
        if m.nflex:
            v = d.flexvert_xpos
            upper = v[:, 2] > v[:, 2].mean()                     # top layer of the grid
            near = np.zeros(len(v), bool)
            for sd in rc.SIDES:
                p, _ = kin_ee(sd)
                near |= np.hypot(v[:, 0] - p[0], v[:, 1] - p[1]) < 0.07
            surf = rc.geometry(sc)["surface_z"]
            r = 0.025
            under = v[upper & near, 2] + r - surf
            rest = v[upper & ~near, 2] + r - surf
            if under.size:
                top = f" | batt surface under palms {1000 * under.mean():+.0f} mm, elsewhere {1000 * rest.mean():+.0f} mm (vs rim)"
        print(f"  {name:20s} arm err {err:.3f} rad | hand on wool {force['batt']:5.1f} N, "
              f"on timber {force['timber']:5.1f} N{top}")

    def tick():
        if plan:
            ql, qr, dur, _ = plan[state["i"]]
            s = min(1.0, (d.time - state["t0"]) / dur)
            w = min_jerk(s)
            ctl.set_arm("left", (1 - w) * state["from"][0] + w * ql)
            ctl.set_arm("right", (1 - w) * state["from"][1] + w * qr)
            if s >= 1.0 and a.diag and plan[state["i"]][3] == "hold":
                report(plan[state["i"] - 1][3])
            if s >= 1.0:
                state["from"] = (ql, qr)
                state["t0"] = d.time
                state["i"] = (state["i"] + 1) % len(plan)
                if state["i"] == 0:
                    state["loops"] += 1
        ctl.apply()
        mujoco.mj_step(m, d)

    if a.headless:
        out = fq_dir = Path(a.snapshot) if a.snapshot else None
        for _ in range(500):          # settle
            ctl.apply(); mujoco.mj_step(m, d)
        if out:
            c = render_top(m, d, out, "before", sc)
        t = time.time()
        loops = a.loops or 1
        while state["loops"] < loops and plan:
            tick()
        for _ in range(1000):         # let the batt relax after release
            ctl.apply(); mujoco.mj_step(m, d)
        print(f"simulated {d.time:.1f}s in {time.time() - t:.1f}s wall")
        if out:
            render_top(m, d, out, "after", sc)
            print(f"frames in {out}: before/after RGB (png), depth in mm (npy), intrinsics (json); "
                  f"bay corners in the image (TL;TR;BR;BL): {c}")
        if out and (REPO / "fill_quality").exists():
            print("score them:\n"
                  f"  python fill_quality/calibrate_bay.py --rgb {out}/before_rgb.png --depth {out}/before_depth_mm.npy "
                  f"--intrinsics {out}/before_intrinsics.json --corners \"{c}\" --bay-width-mm {sc['bay_width'] * 1000:.0f} "
                  f"--bay-length-mm {sc['bay_length'] * 1000:.0f} --out {out}/calib.yaml\n"
                  f"  python fill_quality/measure.py --rgb {out}/after_rgb.png --depth {out}/after_depth_mm.npy "
                  f"--calib {out}/calib.yaml --method test --no-log")
        return

    from mujoco import viewer as mjviewer
    with mjviewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [rc.geometry(sc)["bay_x0"] + 0.15, 0, 0.8]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.2, 215, -28
        while v.is_running():
            t = time.perf_counter()
            for _ in range(10):       # 20 ms of sim per frame
                tick()
            v.sync()
            if a.loops and state["loops"] >= a.loops:
                break
            time.sleep(max(0.0, 0.02 - (time.perf_counter() - t)))


if __name__ == "__main__":
    main()
