#!/usr/bin/env python3
"""Headless scripted demonstrations: the G1 seats a loosely placed batt and presses it flush with both palms. No headset.

What is simulated (all physics, nothing attached or faked): the batt (soft FEM by default) starts slightly offset and a
few cm above the board of the bay, as if a person had laid it in loosely. The robot raises its arms, then presses with both
palms at the reachable spots (about 12-16 cm into the bay, along the length), holds, lifts, and retracts. Each control tick
(30 Hz) is recorded in xr_teleoperate's episode format (head camera image, arm and hand joints, commanded joints), the same
as scripts/teleop_record_sim.sh, so the converter and ACT training take it unchanged.

What it does NOT do: pick the batt up and carry it. With the real 121 x 51.8 x 11.7 cm batt that cannot be done from one
standing spot (the palms reach ~18 cm into the 51.8 cm bay), so only the seating and pressing is scripted.

  conda activate tv
  python sim/scripted_demo.py --episodes 3                 # soft batt (slow: ~4-5x real time), records to teleop.data_root
  python sim/scripted_demo.py --episodes 50 --batt rigid   # fast
Each episode prints how flush the batt ends up (top surface vs the timber rim; 0 = flush, + = proud).
"""
import argparse
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import insulation_sim as ins  # noqa: E402
import reach_check as rc      # noqa: E402
import teleop_sim as ts       # noqa: E402

import mujoco  # noqa: E402

REPO = HERE.parent


def flushness(m, d, sc, rigid):
    """Batt top surface minus the timber rim, in mm (0 = flush, positive = proud)."""
    surf = rc.geometry(sc)["surface_z"]
    if rigid:
        return 1000 * (d.body("batt").xpos[2] + sc["batt_thickness"] / 2 - surf)
    v = d.flexvert_xpos
    return 1000 * (v[v[:, 2] > v[:, 2].mean(), 2].mean() + 0.025 - surf)


def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    tc = cfg.get("teleop", {})
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--batt", choices=["soft", "rigid"], default="soft")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--frequency", type=float, default=tc.get("frequency", 30))
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--task-dir", default=str(Path(tc.get("data_root", "~/datasets/g1_insulation_sim")).expanduser()))
    ap.add_argument("--task-name", default=tc.get("task_name", "insulate_bay"))
    ap.add_argument("--task-goal", default="seat the loosely placed batt and press it flush")
    ap.add_argument("--task-desc", default="A batt lies loosely in the bay. Press it flush with both palms at the reachable spots, then retract.")
    ap.add_argument("--task-steps", default="step1: raise arms; step2: press both palms; step3: hold; step4: retract;")
    ap.add_argument("--max-offset", type=float, default=0.004, help="m, random batt offset in x and y (the clear gap is 5 mm)")
    ap.add_argument("--max-drop", type=float, default=0.025, help="m, the batt starts up to this high above the board")
    a = ap.parse_args()
    rigid = a.batt == "rigid"

    xr_root = Path(cfg["paths"]["xr_teleoperate"]).expanduser()
    sys.path.insert(0, str(xr_root))
    os.chdir(xr_root / "teleop")
    from teleop.utils.episode_writer import EpisodeWriter

    ins.use_hand("inspire")
    sc0 = dict(cfg["scene"])
    kin = rc.Robot(rc.build_scene(sc0).compile())
    print("planning the presses (IK) ...", flush=True)
    plan = ins.press_plan(kin, sc0)
    print("plan:", " -> ".join(p[3] for p in plan), flush=True)
    rng = np.random.default_rng(a.seed)
    recorder = None
    if not a.no_record:
        recorder = EpisodeWriter(task_dir=os.path.join(a.task_dir, a.task_name), task_goal=a.task_goal, task_desc=a.task_desc,
                                 task_steps=a.task_steps, frequency=a.frequency, image_size=[ts.IMG_HW[1], ts.IMG_HW[0]],
                                 rerun_log=False)
        print("recording to", os.path.join(a.task_dir, a.task_name), flush=True)

    dt_tick = 1.0 / a.frequency
    results = []
    for ep in range(a.episodes):
        t_wall = time.time()
        sc = dict(sc0)
        sc.update(batt_dx=rng.uniform(-a.max_offset, a.max_offset), batt_dy=rng.uniform(-a.max_offset, a.max_offset),
                  batt_dz=rng.uniform(0.0, a.max_drop))
        m = mujoco.MjModel.from_xml_string(ts.add_head_camera(ins.build_xml(sc, kin.pelvis_z, rigid, "inspire")))
        d = mujoco.MjData(m)
        ctl = ins.Controller(m, d, kin.home, kin)
        arm = ts.SimArm(m, d, ctl)
        hands = ts.SimHands(m, d, ctl)
        renderer = mujoco.Renderer(m, *ts.IMG_HW)
        n_sub = max(1, int(round(dt_tick / m.opt.timestep)))
        for _ in range(500):                                  # the batt settles in the bay, arms hang at the sides
            ctl.apply(); mujoco.mj_step(m, d)
        speed = rng.uniform(0.9, 1.15)                        # operator-like timing variation
        if recorder is not None:
            recorder.create_episode()
        idx, t0, frm = 0, d.time, (ctl.arm("left"), ctl.arm("right"))
        n_frames, done = 0, False
        while not done:
            ql, qr, dur, _ = plan[idx]
            s = min(1.0, (d.time - t0) / (dur * speed))
            w = ins.min_jerk(s)
            ctl.set_arm("left", (1 - w) * frm[0] + w * ql)
            ctl.set_arm("right", (1 - w) * frm[1] + w * qr)
            if s >= 1.0:
                frm, t0, idx = (ql, qr), d.time, idx + 1
                done = idx >= len(plan)
            if recorder is not None:
                renderer.update_scene(d, camera="head")
                img = np.ascontiguousarray(renderer.render()[..., ::-1])
                q = arm.q()
                st_l, st_r = hands.state()
                tgt = arm.target()
                ones = np.ones(6).tolist()
                states = {"left_arm": {"qpos": q[:7].tolist(), "qvel": [], "torque": []},
                          "right_arm": {"qpos": q[7:].tolist(), "qvel": [], "torque": []},
                          "left_ee": {"qpos": st_l.tolist(), "qvel": [], "torque": []},
                          "right_ee": {"qpos": st_r.tolist(), "qvel": [], "torque": []}, "body": {"qpos": []}}
                actions = {"left_arm": {"qpos": tgt[:7].tolist(), "qvel": [], "torque": []},
                           "right_arm": {"qpos": tgt[7:].tolist(), "qvel": [], "torque": []},
                           "left_ee": {"qpos": ones, "qvel": [], "torque": []},
                           "right_ee": {"qpos": ones, "qvel": [], "torque": []}, "body": {"qpos": []}}
                recorder.add_item(colors={"color_0": img}, depths={}, states=states, actions=actions)
                n_frames += 1
            for _ in range(n_sub):
                ctl.apply(); mujoco.mj_step(m, d)
        for _ in range(500):                                  # let the batt relax after the last press
            ctl.apply(); mujoco.mj_step(m, d)
        fl = flushness(m, d, sc, rigid)
        results.append(fl)
        if recorder is not None:
            recorder.save_episode()
            while not recorder.is_ready():
                time.sleep(0.05)
        print(f"episode {ep + 1}/{a.episodes}: {n_frames} frames, batt start offset ({1000 * sc['batt_dx']:+.1f}, "
              f"{1000 * sc['batt_dy']:+.1f}) mm, dropped from {1000 * sc['batt_dz']:.0f} mm; ends {fl:+.1f} mm vs the rim "
              f"({'flush' if abs(fl) <= 5 else 'NOT flush'}); {time.time() - t_wall:.0f} s", flush=True)
        del renderer
    if recorder is not None:
        recorder.close()
    r = np.array(results)
    print(f"done: {len(r)} episodes, final surface vs rim: mean {r.mean():+.1f} mm, range {r.min():+.1f}..{r.max():+.1f} mm; "
          f"{int((np.abs(r) <= 5).sum())}/{len(r)} within 5 mm", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
