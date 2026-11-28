#!/usr/bin/env python3
"""Can a standing G1 reach the whole bay with its palms? (MuJoCo, kinematics only)

Puts the G1 (29 DoF; arm kinematics from xr_teleoperate's model) standing at the event mock-up
(two stacked timber elements, the top one is insulated; configs/task.yaml scene), then runs IK for the hands with palms facing
DOWN (pressing pose) over a grid covering one bay. Only the 14 ARM joints move: during
teleop and policy runs the legs and waist belong to Unitree's balance controller, exactly
as in xr_teleoperate's IK. The hand point is xr_teleoperate's 'L_ee'/'R_ee'
(wrist_yaw_link + 5 cm, Dex3) or the Inspire palm centre (+11 cm), per robot.ee in configs/task.yaml,
held a few cm above the surface (palm thickness).

  conda activate g1sim
  python sim/reach_check.py                        # reach map PNG + table, using configs/task.yaml scene
  python sim/reach_check.py --view                 # also open the 3-D viewer and animate presses
  python sim/reach_check.py --sweep                # how reach changes with table height / standing distance
  python sim/reach_check.py --table-height 0.65    # override any scene value

Not modelled: balance (robot is pinned), collisions with the table/wall, leaning or
stepping, joint torques while pressing. Treat the result as an upper bound on reach.
"""
import argparse
import time
from pathlib import Path

import mujoco
import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent
_PATHS = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())["paths"]
MODEL = Path(_PATHS["xr_teleoperate"]).expanduser() / "assets/g1/g1_body29_hand14.xml"   # G1 29-DoF + Dex3 (MJCF)
SIDES = ("left", "right")
ARM_JOINTS = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
EE_OFFSET = np.array([0.05, 0.0, 0.0])          # xr_teleoperate robot_arm_ik.py L_ee / R_ee
PALM_NORMAL = {"left": np.array([0, -1.0, 0]), "right": np.array([0, 1.0, 0])}  # in wrist_yaw_link frame
PALM_CLEARANCE = 0.03                            # ee point height above the surface when pressing
STANCE = {"hip_pitch": -0.1, "knee": 0.3, "ankle_pitch": -0.2}  # Unitree default standing pose
POS_TOL, ANG_TOL = 0.015, np.deg2rad(15)


# ---------------------------------------------------------------- scene
def build_scene(sc):
    spec = mujoco.MjSpec.from_file(str(MODEL))
    spec.compiler.meshdir = str(MODEL.parent / "meshes")
    wb = spec.worldbody
    spec.visual.headlight.ambient = [0.4, 0.4, 0.4]
    spec.visual.headlight.diffuse = [0.6, 0.6, 0.6]

    def box(name, center, half, rgba):
        g = wb.add_geom()
        g.name, g.type, g.pos, g.size, g.rgba = name, mujoco.mjtGeom.mjGEOM_BOX, center, half, rgba
        g.contype = g.conaffinity = 0

    fl = wb.add_geom()
    fl.type, fl.size, fl.rgba = mujoco.mjtGeom.mjGEOM_PLANE, [3, 3, 0.05], [0.85, 0.85, 0.85, 1]
    fl.contype = fl.conaffinity = 0

    for name, c, h, rgba in element_boxes(sc):
        box(name, c, h, rgba)
    g = geometry(sc)
    L, hw = sc["bay_length"], sc["bay_width"] / 2
    box("batt", [g["bay_x0"] + L / 2, g["shift_y"], g["surface_z"] - 0.02], [L / 2, hw, 0.02], [0.55, 0.42, 0.3, 0.55])
    return spec


def geometry(sc):
    """Key positions (m, pelvis at x=0, robot faces +x). The element's long side faces the robot:
    bay_width runs along y (robot's left-right), bay_length along x (away from the robot)."""
    toe_x = 0.17                                     # G1 toe tip ahead of pelvis in the standing pose
    table_edge_x = toe_x + sc["toe_to_table_edge"]   # outer near edge of the elements
    fw = sc["frame_width"]
    return {"shift_y": sc.get("table_shift_y", 0.0),             # table centre line, sideways from the robot (+y = robot's left)
            "table_edge_x": table_edge_x,
            "bay_x0": table_edge_x + fw,                         # inner near edge of the bay
            "surface_z": sc["element_top"],                      # timber rim = flush insulation surface
            "floor_z": sc["element_top"] - sc["bay_depth"],      # top of the element's board
            "outer": (sc["bay_length"] + 2 * fw, sc["bay_width"] + 2 * fw)}


WOOD, BOARD, PLINTH = [0.85, 0.7, 0.5, 1], [0.78, 0.66, 0.48, 1], [0.08, 0.08, 0.08, 1]


def element_boxes(sc):
    """(name, centre, half-size, rgba) for the plinth, the lower element and the top element (frame + board)."""
    g = geometry(sc)
    fw, top, ex = sc["frame_width"], sc["element_top"], g["table_edge_x"]
    lx, ly = g["outer"]
    cx = ex + lx / 2
    sy = g["shift_y"]
    out = []
    lower_bot = sc["lower_element_top"] - sc["element_height"]
    s = sc["plinth_setback"]
    out.append(("plinth", [cx, sy, lower_bot / 2], [lx / 2 - s, ly / 2 - s, lower_bot / 2], PLINTH))
    board_t = sc["element_height"] - sc["bay_depth"]
    for tag, rim in (("lower", sc["lower_element_top"]), ("top", top)):
        bot = rim - sc["element_height"]
        zf = (bot + board_t + rim) / 2                       # frame members sit on the board
        hz = (rim - bot - board_t) / 2
        out += [(f"{tag}_board", [cx, sy, bot + board_t / 2], [lx / 2, ly / 2, board_t / 2], BOARD),
                (f"{tag}_near", [ex + fw / 2, sy, zf], [fw / 2, ly / 2, hz], WOOD),
                (f"{tag}_far", [ex + lx - fw / 2, sy, zf], [fw / 2, ly / 2, hz], WOOD),
                (f"{tag}_left", [cx, sy + ly / 2 - fw / 2, zf], [lx / 2 - fw, fw / 2, hz], WOOD),
                (f"{tag}_right", [cx, sy - ly / 2 + fw / 2, zf], [lx / 2 - fw, fw / 2, hz], WOOD)]
    return out


class Robot:
    def __init__(self, model):
        self.m, self.d = model, mujoco.MjData(model)
        m = self.m
        self.q_adr = {s: np.array([m.joint(f"{s}_{j}_joint").qposadr[0] for j in ARM_JOINTS]) for s in SIDES}
        self.v_adr = {s: np.array([m.joint(f"{s}_{j}_joint").dofadr[0] for j in ARM_JOINTS]) for s in SIDES}
        self.lim = {s: np.array([m.jnt_range[m.joint(f"{s}_{j}_joint").id] for j in ARM_JOINTS]) for s in SIDES}
        self.wrist = {s: m.body(f"{s}_wrist_yaw_link").id for s in SIDES}
        self.stand()

    def stand(self):
        m, d = self.m, self.d
        d.qpos[:] = 0
        d.qpos[3] = 1.0  # unit quaternion
        for s in SIDES:
            for j, v in STANCE.items():
                d.qpos[m.joint(f"{s}_{j}_joint").qposadr[0]] = v
        d.qpos[2] = 1.0
        mujoco.mj_forward(m, d)
        feet = [i for i in range(m.ngeom) if m.body(m.geom_bodyid[i]).name.endswith("ankle_roll_link")
                and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE]
        sole = min(d.geom_xpos[i][2] - m.geom_size[i][0] for i in feet)
        d.qpos[2] = 1.0 - sole
        # arms: relaxed, slightly forward
        for s in SIDES:
            d.qpos[self.q_adr[s]] = [0.3, 0.25 if s == "left" else -0.25, 0, 1.0, 0, 0, 0]
        mujoco.mj_forward(m, d)
        self.home = d.qpos.copy()
        self.pelvis_z = d.qpos[2]

    def ee(self, s):
        b = self.d.body(self.wrist[s])
        R = b.xmat.reshape(3, 3)
        return b.xpos + R @ EE_OFFSET, R @ PALM_NORMAL[s]

    def ik(self, s, target, normal=np.array([0, 0, -1.0]), seeds=4, iters=150, rng=None, q_pref=None, w_pref=0.0):
        """Damped least squares on the 7 arm joints. Returns (ok, q, pos_err, ang_err).
        q_pref/w_pref: optional posture preference in the task null space (e.g. elbows out)."""
        m, d = self.m, self.d
        qa, va, lim = self.q_adr[s], self.v_adr[s], self.lim[s]
        rng = rng or np.random.default_rng(0)
        best = (False, None, np.inf, np.inf)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        starts = [self.home[qa]] + [rng.uniform(lim[:, 0], lim[:, 1]) * 0.6 for _ in range(seeds - 1)]
        for q0 in starts:
            d.qpos[:] = self.home
            d.qpos[qa] = q0
            for _ in range(iters):
                mujoco.mj_kinematics(m, d)
                p, n = self.ee(s)
                ep = target - p
                er = np.cross(n, normal)
                if np.linalg.norm(ep) < 1e-3 and np.linalg.norm(er) < 1e-2:
                    break
                mujoco.mj_comPos(m, d)
                mujoco.mj_jac(m, d, jp, jr, p, self.wrist[s])
                J = np.vstack([jp[:, va], 0.3 * jr[:, va]])
                e = np.concatenate([ep, 0.3 * er])
                Jp = J.T @ np.linalg.inv(J @ J.T + 1e-3 * np.eye(6))
                dq = Jp @ e
                if q_pref is not None and w_pref > 0:
                    dq += (np.eye(len(qa)) - Jp @ J) @ (w_pref * (q_pref - d.qpos[qa]))
                d.qpos[qa] = np.clip(d.qpos[qa] + np.clip(dq, -0.2, 0.2), lim[:, 0], lim[:, 1])
            mujoco.mj_kinematics(m, d)
            p, n = self.ee(s)
            pe, ae = np.linalg.norm(target - p), np.arccos(np.clip(n @ normal, -1, 1))
            ok = pe < POS_TOL and ae < ANG_TOL
            if ok or pe + 0.1 * ae < best[2] + 0.1 * best[3]:
                best = (ok, d.qpos[qa].copy(), pe, ae)
            if ok:
                break
        return best


# ---------------------------------------------------------------- analysis
def reach_map(robot, sc, step=0.05):
    g = geometry(sc)
    z = g["surface_z"] + PALM_CLEARANCE
    hw = sc["bay_width"] / 2 - 0.03
    xs = np.round(np.arange(g["bay_x0"] + 0.03, g["bay_x0"] + sc["bay_length"] + 1e-6, step), 3)
    ys = np.round(np.linspace(-hw, hw, int(round(2 * hw / step)) + 1), 3)
    ok = {s: np.zeros((len(xs), len(ys)), bool) for s in SIDES}
    qs = {s: {} for s in SIDES}
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            for s in SIDES:
                good, q, *_ = robot.ik(s, np.array([x, y, z]))
                ok[s][i, j] = good
                if good:
                    qs[s][(i, j)] = q
    return xs, ys, ok, qs


def two_palm_depth(robot, sc, step=0.05, spread=0.12):
    """Furthest distance into the bay (from its near edge) where BOTH palms can press at once,
    left at +spread, right at -spread. Returns (depth_m, first_unreachable_from_near_edge)."""
    g = geometry(sc)
    z = g["surface_z"] + PALM_CLEARANCE
    reach, near_ok = 0.0, None
    for x in np.arange(g["bay_x0"] + 0.03, g["bay_x0"] + sc["bay_length"] + 1e-6, step):
        l = robot.ik("left", np.array([x, spread, z]))[0]
        r = robot.ik("right", np.array([x, -spread, z]))[0]
        if near_ok is None:
            near_ok = l and r
        if l and r:
            reach = x - g["bay_x0"]
    return reach, near_ok


def plot(xs, ys, ok, sc, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    g = geometry(sc)
    code = ok["left"].astype(int) + 2 * ok["right"].astype(int)  # 0 none, 1 L, 2 R, 3 both
    fig, ax = plt.subplots(figsize=(6, 7))
    cmap = ListedColormap(["#d9534f", "#5bc0de", "#f0ad4e", "#5cb85c"])
    st = xs[1] - xs[0] if len(xs) > 1 else 0.05
    ax.imshow(code, origin="lower", cmap=cmap, vmin=0, vmax=3, aspect="equal",
              extent=[ys[0] - st / 2, ys[-1] + st / 2, xs[0] - g["bay_x0"] - st / 2, xs[-1] - g["bay_x0"] + st / 2])
    hw = sc["bay_width"] / 2
    ax.plot([-hw, hw, hw, -hw, -hw], [0, 0, sc["bay_length"], sc["bay_length"], 0], "k-", lw=2)
    ax.invert_xaxis()  # robot's left on the left when looking from behind the robot
    ax.set_xlabel("lateral position in bay [m]  (+ = robot's left)")
    ax.set_ylabel("distance into bay from its near edge [m]")
    ax.set_title(f"G1 palm reach (arms only, palms down)\nsurface {g['surface_z']:.2f} m above floor, "
                 f"bay starts {g['bay_x0']:.2f} m ahead of pelvis")
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=c, label=l) for c, l in
                       zip(cmap.colors, ["neither hand", "left only", "right only", "both hands"])],
              loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=120)


def view(model, robot, sc, xs, ys, ok, qs):
    import mujoco.viewer
    g = geometry(sc)
    z = g["surface_z"] + 0.005
    m, d = model, robot.d
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [g["bay_x0"] + 0.3, 0, 0.8]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.6, 210, -30
        # markers: green = both, blue/orange = one hand, red = none
        cols = {0: [0.85, 0.2, 0.2, 1], 1: [0.2, 0.6, 0.9, 1], 2: [0.95, 0.6, 0.2, 1], 3: [0.2, 0.8, 0.2, 1]}
        rows = [i for i in range(len(xs))]
        k = 0
        while v.is_running():
            with v.lock():
                v.user_scn.ngeom = 0
                for i, x in enumerate(xs):
                    for j, y in enumerate(ys):
                        c = int(ok["left"][i, j]) + 2 * int(ok["right"][i, j])
                        if v.user_scn.ngeom < v.user_scn.maxgeom:
                            mujoco.mjv_initGeom(v.user_scn.geoms[v.user_scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                                [0.012, 0, 0], [x, y, z], np.eye(3).ravel(), np.array(cols[c], np.float32))
                            v.user_scn.ngeom += 1
                # animate a two-palm press at the next row both hands can reach
                i = rows[k % len(rows)]
                jl, jr = int(np.argmin(np.abs(ys - 0.12))), int(np.argmin(np.abs(ys + 0.12)))
                d.qpos[:] = robot.home
                if (i, jl) in qs["left"]:
                    d.qpos[robot.q_adr["left"]] = qs["left"][(i, jl)]
                if (i, jr) in qs["right"]:
                    d.qpos[robot.q_adr["right"]] = qs["right"][(i, jr)]
                mujoco.mj_forward(m, d)
            v.sync()
            k += 1
            time.sleep(0.6)


def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    sc = dict(cfg["scene"])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k, v in sc.items():
        ap.add_argument(f"--{k.replace('_', '-')}", type=float, default=v)
    ap.add_argument("--view", action="store_true", help="open the MuJoCo viewer")
    ap.add_argument("--sweep", action="store_true", help="table height x standing distance sweep")
    ap.add_argument("--out", default=str(REPO / "results" / "reach_map.png"))
    a = ap.parse_args()
    sc = {k: getattr(a, k) for k in sc}
    global EE_OFFSET
    if cfg["robot"]["ee"].startswith("inspire"):
        EE_OFFSET = np.array([0.11, 0.0, 0.0])      # Inspire palm centre (same as sim/insulation_sim.py)

    spec = build_scene(sc)
    model = spec.compile()
    robot = Robot(model)
    g = geometry(sc)
    print(f"pelvis {robot.pelvis_z:.2f} m | element rim {g['surface_z']:.3f} m, bay floor {g['floor_z']:.3f} m | "
          f"bay near edge {g['bay_x0']:.2f} m ahead of pelvis | bay {sc['bay_width']:.3f} (L-R) x "
          f"{sc['bay_length']:.3f} m (deep)")

    t = time.time()
    xs, ys, ok, qs = reach_map(robot, sc)
    either = ok["left"] | ok["right"]
    both_cols = np.where(either.all(axis=1))[0]
    full_depth = (xs[both_cols[-1]] - g["bay_x0"]) if len(both_cols) and both_cols[0] == 0 else 0.0
    depth, near_ok = two_palm_depth(robot, sc)
    print(f"\nreach map ({time.time() - t:.0f}s):")
    print(f"  bay area reachable by at least one palm : {100 * either.mean():.0f}%")
    print(f"  full bay width covered up to            : {full_depth:.2f} m into the bay")
    print(f"  two-palm press (palms 24 cm apart) up to: {depth:.2f} m into the bay"
          + ("" if near_ok else "  (NOT reachable even at the near edge)"))
    print(f"  bay depth {sc['bay_length']:.2f} m -> "
          + ("whole depth reachable" if full_depth >= sc["bay_length"] - 0.06 else
             f"only the first {full_depth:.2f} m (full width) can be pressed from one standing spot"))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    plot(xs, ys, ok, sc, a.out)
    print(f"  map saved: {a.out}")

    if a.sweep:
        heights = [0.70, 0.75, 0.81, 0.88, 0.95]
        gaps = [-0.05, 0.0, 0.10]
        print("\nTwo-palm press depth [m into bay] - rows: element rim height, cols: toe-to-element-edge gap")
        print("rim_h   | " + " | ".join(f"gap {gp:+.2f}" for gp in gaps))
        for h in heights:
            cells = []
            for gp in gaps:
                s2 = dict(sc, element_top=h, toe_to_table_edge=gp)
                dd, nok = two_palm_depth(robot, s2)
                cells.append(f"{dd:9.2f}" if nok else "     none")
            print(f"  {h:.2f}  | " + " | ".join(cells))

    if a.view:
        view(model, robot, sc, xs, ys, ok, qs)


if __name__ == "__main__":
    main()
