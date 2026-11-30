#!/usr/bin/env python3
"""Concept video (animation, not physics) of the slide-in + seat-and-press task, to check the plan with the team.

  conda activate tv
  python sim/concept_video.py            # -> docs/concept_slide_press.mp4

Layout (team, 28 Nov): a flat surface at rim height along the bay's FAR long side; the batt lies flat on it. 1) the
robot stands behind the surface and pushes the batt a little towards the bay; 2) walks round to the bay's other long
side; 3) puts its palms on the batt and pulls it the rest of the way, it drops in; 4) presses middle, left, right.
The robot's legs are not animated (it glides); arm poses come from the same IK as the controller steering.
"""
import sys
from pathlib import Path

import cv2
import mujoco
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import digital_twin as dt          # noqa: E402
import insulation_sim as ins       # noqa: E402
import reach_check as rc           # noqa: E402
from gamepad_arms import GamepadArms, _rot   # noqa: E402

REPO = HERE.parent
FPS, W, H = 30, 960, 540


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    sc = dict(cfg["scene"])
    sc["toe_to_table_edge"] = 0.02
    ins.use_hand("inspire")
    kin = rc.Robot(rc.build_scene(sc).compile())
    g = rc.geometry(sc)
    _, spec = dt.build_twin(sc, kin, keep_batt=False)
    fw = sc["frame_width"]
    ex0, ex1 = g["table_edge_x"], g["table_edge_x"] + sc["bay_length"] + 2 * fw     # element outer x range
    ey = sc["bay_width"] / 2 + fw                                                      # element outer half length (y)
    rim, floor = g["surface_z"], g["floor_z"]
    plat_w = ex1 - ex0                                     # flat surface along the FAR long side, as wide as an element
    p = spec.worldbody.add_geom()
    p.name, p.type = "flat_surface", mujoco.mjtGeom.mjGEOM_BOX
    p.pos, p.size = [ex1 + plat_w / 2, 0.0, rim / 2], [plat_w / 2, ey, rim / 2]
    p.rgba, p.contype, p.conaffinity = [0.55, 0.55, 0.6, 1], 0, 0
    bh = [sc["bay_length"] / 2 - 0.004, sc["bay_width"] / 2 - 0.004, sc["batt_thickness"] / 2]
    bb = spec.worldbody.add_body()
    bb.name, bb.mocap = "batt_anim", True
    bg = bb.add_geom()
    bg.type, bg.size, bg.rgba = mujoco.mjtGeom.mjGEOM_BOX, bh, [0.55, 0.42, 0.28, 1]
    bg.contype = bg.conaffinity = 0
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    m = spec.compile()
    d = mujoco.MjData(m)
    tw_q = {n: m.joint(n).qposadr[0] for n in dt.G1_JOINTS}
    base = m.joint("floating_base").qposadr[0]
    for n in dt.G1_JOINTS:
        d.qpos[tw_q[n]] = kin.home[kin.m.joint(n).qposadr[0]]
    arms = GamepadArms(kin)
    arms.sync(np.concatenate([kin.home[kin.q_adr[s]] for s in rc.SIDES]))
    cx = (ex0 + ex1) / 2                                   # bay centre line (x)
    batt_start = np.array([ex1 + fw + bh[0], 0.0, rim + bh[2]])
    batt_end = np.array([cx, 0.0, floor + bh[2]])
    # ---- keyframes: (time, base x, y, yaw, batt x, batt z, palm targets world or None, palm pose, caption)
    toe = 0.17
    K = []

    def k(t, bx, by, yaw, batt_x, batt_z, palms, pose, cap):
        K.append((t, bx, by, yaw, batt_x, batt_z, palms, pose, cap))

    top = rim + 2 * bh[2]                                   # top of the batt while it lies on the surface / rim
    hz = rim + bh[2] + 0.02                                 # palm height on the batt's side face
    bx0 = ex1 + fw + bh[0]                                  # batt on the flat surface, 5 cm from the bay's far timber
    far_x = ex1 + plat_w + toe + 0.03                       # robot behind the flat surface, facing -x (towards the bay)
    near_x = ex0 - toe - 0.02                               # robot at the bay's free long side, facing +x
    push1 = 0.30
    cap1, cap2, cap3, cap4 = ("1. batt lies flat on the surface along the bay's long side; robot pushes it a little",
                              "2. robot walks round to the other long side of the bay (not learned: same path every time)",
                              "3. 'adjust the next side': palms on the batt, pull it the rest of the way; it drops in",
                              "4. press flush: middle, left, right - done")
    back = lambda bx: bx + bh[0]                            # batt face towards the far robot
    front = lambda bx: bx - bh[0]                           # batt leading edge (towards the bay / near side)
    k(0.0, far_x, 0.0, np.pi, bx0, batt_start[2], None, "ready", cap1)
    k(2.0, far_x, 0.0, np.pi, bx0, batt_start[2], [(back(bx0) + 0.02, -0.15, hz), (back(bx0) + 0.02, 0.15, hz)], "push", cap1)
    k(4.5, far_x, 0.0, np.pi, bx0 - push1, batt_start[2], [(back(bx0 - push1) + 0.02, -0.15, hz), (back(bx0 - push1) + 0.02, 0.15, hz)], "push", cap1)
    k(5.5, far_x, 0.0, np.pi, bx0 - push1, batt_start[2], None, "ready", cap1)
    bx1 = bx0 - push1
    k(7.0, far_x + 0.2, 0.0, np.pi, bx1, batt_start[2], None, "ready", cap2)
    k(9.5, far_x + 0.1, ey + 0.45, np.pi / 2, bx1, batt_start[2], None, "ready", cap2)
    k(12.0, (far_x + near_x) / 2, ey + 0.5, np.pi / 2, bx1, batt_start[2], None, "ready", cap2)
    k(14.5, near_x - 0.1, ey + 0.4, 0.0, bx1, batt_start[2], None, "ready", cap2)
    k(16.5, near_x, 0.0, 0.0, bx1, batt_start[2], None, "press", cap3)
    grab = front(bx1) + 0.10                                # palms down on the batt, 10 cm behind its leading edge
    k(18.0, near_x, 0.0, 0.0, bx1, batt_start[2], [(grab, 0.15, top + 0.05), (grab, -0.15, top + 0.05)], "press", cap3)
    k(19.0, near_x, 0.0, 0.0, bx1, batt_start[2], [(grab, 0.15, top - 0.005), (grab, -0.15, top - 0.005)], "press", cap3)
    pull = bx1 - batt_end[0]
    k(21.5, near_x, 0.0, 0.0, batt_end[0], batt_start[2], [(grab - pull, 0.15, top - 0.005), (grab - pull, -0.15, top - 0.005)], "press", cap3)
    k(22.5, near_x, 0.0, 0.0, batt_end[0], batt_end[2], [(grab - pull, 0.15, top + 0.06), (grab - pull, -0.15, top + 0.06)], "press", cap3)
    t = 23.5
    k(t, near_x, 0.0, 0.0, batt_end[0], batt_end[2], None, "press", cap4)
    zb = batt_end[2]
    press_z = rim - 0.01
    for name, py in (("middle", 0.0), ("left", 0.38), ("right", -0.38)):
        t += 1.2
        k(t, near_x, py, 0.0, batt_end[0], zb, None, "press", cap4)
        t += 1.0
        k(t, near_x, py, 0.0, batt_end[0], zb, [(ex0 + fw + 0.12, py + 0.12, rim + 0.06), (ex0 + fw + 0.12, py - 0.12, rim + 0.06)], "press", cap4 + f"  ({name})")
        t += 0.8
        k(t, near_x, py, 0.0, batt_end[0], zb, [(ex0 + fw + 0.12, py + 0.12, press_z), (ex0 + fw + 0.12, py - 0.12, press_z)], "press", cap4 + f"  ({name})")
        t += 0.8
        k(t, near_x, py, 0.0, batt_end[0], zb, [(ex0 + fw + 0.12, py + 0.12, rim + 0.08), (ex0 + fw + 0.12, py - 0.12, rim + 0.08)], "press", cap4 + f"  ({name})")
    t += 1.5
    k(t, near_x, 0.0, 0.0, batt_end[0], zb, None, "ready", cap4)
    t += 1.5
    k(t, near_x, 0.0, 0.0, batt_end[0], zb, None, "ready", "done")

    ready = {s: np.array([0.25, (1 if s == "left" else -1) * 0.20, 0.95]) for s in rc.SIDES}
    R_pose = {name: {s: _rot(*rpy, s) for s in rc.SIDES} for name, rpy in
              (("press", (1.57, 0.0, 0.0)), ("push", (1.57, -1.3, 0.0)), ("ready", (0.0, 0.0, 0.0)))}

    def at(tq):
        for i in range(len(K) - 1):
            if K[i][0] <= tq <= K[i + 1][0]:
                a, b = K[i], K[i + 1]
                s = smooth((tq - a[0]) / max(b[0] - a[0], 1e-6))
                return a, b, s
        return K[-1], K[-1], 1.0

    def palms_local(kf, bx, by, yaw):
        """palm targets of keyframe kf in the pelvis frame (x forward, z absolute)."""
        if kf[6] is None:
            return ready
        out = {}
        c, s_ = np.cos(-yaw), np.sin(-yaw)
        for side, pw in zip(rc.SIDES, kf[6]):
            dx, dy = pw[0] - bx, pw[1] - by
            out[side] = np.array([c * dx - s_ * dy, s_ * dx + c * dy, pw[2]])
        if out["left"][1] < out["right"][1]:                # keep left hand on the left
            out["left"], out["right"] = out["right"], out["left"]
        return out

    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    out_path = REPO / "docs" / "concept_slide_press.mp4"
    vw = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    T = K[-1][0] + 1.0
    q_arm = {s: kin.home[kin.q_adr[s]].copy() for s in rc.SIDES}
    for fi in range(int(T * FPS)):
        tq = fi / FPS
        a, b, s = at(tq)
        bx, by_, yaw = [(1 - s) * a[j] + s * b[j] for j in (1, 2, 3)]
        batt_x, batt_z = (1 - s) * a[4] + s * b[4], (1 - s) * a[5] + s * b[5]
        pa, pb = palms_local(a, bx, by_, yaw), palms_local(b, bx, by_, yaw)
        pose = b[7] if s > 0.3 else a[7]
        for side in rc.SIDES:
            tgt = (1 - s) * pa[side] + s * pb[side]
            q_arm[side], _ = arms._ik(side, tgt, R_pose[pose][side], (1 if side == "left" else -1) * 0.25, q_arm[side], iters=12)
        d.qpos[base:base + 3] = [bx, by_, kin.pelvis_z]
        d.qpos[base + 3:base + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        for side in rc.SIDES:
            for j, jn in enumerate(rc.ARM_JOINTS):
                d.qpos[tw_q[f"{side}_{jn}_joint"]] = q_arm[side][j]
        d.mocap_pos[0] = [batt_x, 0.0, batt_z]
        d.mocap_quat[0] = [1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        cam.lookat[:] = [ex1, 0.1, 0.75]
        cam.distance, cam.azimuth, cam.elevation = 3.8, 235 - 30 * np.sin(tq / T * np.pi), -34
        r.update_scene(d, cam)
        img = np.ascontiguousarray(r.render()[..., ::-1])
        cap = b[8] if s > 0.5 else a[8]
        cv2.rectangle(img, (0, 0), (W, 34), (30, 30, 30), -1)
        cv2.putText(img, cap, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"{tq:4.1f}s  concept animation (not physics)", (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (230, 230, 230), 1, cv2.LINE_AA)
        vw.write(img)
        if fi in (int(4 * FPS), int(11 * FPS), int(20 * FPS), int(22.8 * FPS), int((T - 8) * FPS)):
            cv2.imwrite(str(Path(sys.argv[1]) / f"frame_{fi:04d}.jpg") if len(sys.argv) > 1 else "/dev/null", img)
    vw.release()
    print(f"{out_path} ({T:.0f} s)")


if __name__ == "__main__":
    main()
