#!/usr/bin/env python3
"""Teleoperate the simulated G1 with a Meta Quest 3 and record demonstrations (MuJoCo).

Sim counterpart of xr_teleoperate's teleop_hand_and_arm.py: the same Quest input (hand tracking through
televuer), the same arm IK and Inspire hand retargeting, the same keys, and the same episode format
(<task-dir>/<task-name>/episode_XXXX/data.json + colors/), so unitree_lerobot's converter, ACT training and
the eval scripts work on sim data exactly as on real data. The operator sees the sim robot's head camera
in the headset. Run it in the `tv` conda env (needs `pip install mujoco==3.17.0` there, nothing else changes):

  conda activate tv
  python sim/teleop_sim.py --task pickplace --record          # Quest: open the URL it prints (https://<ip>:8012/?ws=wss://<ip>:8012)
  python sim/teleop_sim.py --task press                       # rigid batt lies in the bay, press only
  python sim/teleop_sim.py --fake-tele --record --episodes 3  # no headset: synthetic operator, to test the pipeline

Keys (terminal): r = start following your hands, s = start / stop+save an episode, x = reset the scene,
q = quit. Nothing here talks to the real robot or to DDS.

The real-robot counterpart is scripts/teleop_record.sh.
"""
import argparse
import os
import re
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")        # off-screen head camera; the viewer window uses GLFW on its own

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import insulation_sim as ins   # noqa: E402  (scene XML, PD controller, IK helpers)
import reach_check as rc       # noqa: E402
import controller_control as cc  # noqa: E402  (Quest controller scheme)

import mujoco  # noqa: E402

REPO = HERE.parent
HEAD_CAM = {"pos": (0.0576235, 0.01753, 0.42987), "pitch": 0.8307767239493009}   # D435i on torso_link (Unitree URDF)
HEAD_FOVY = 55.0
IMG_HW = (480, 640)
# Inspire joint order of xr_teleoperate (pinky, ring, middle, index, thumb bend, thumb rotation) and their ranges;
# xr_teleoperate normalises each to 0 = closed .. 1 = open before sending it to the hand.
INSPIRE_RANGE = [(0.0, 1.7)] * 4 + [(0.0, 0.5), (-0.1, 1.3)]
INSPIRE_JOINTS = {"left": [f"L_{n}_joint" for n in ("pinky_proximal", "ring_proximal", "middle_proximal", "index_proximal",
                                                    "thumb_proximal_pitch", "thumb_proximal_yaw")],
                  "right": [f"R_{n}_joint" for n in ("pinky_proximal", "ring_proximal", "middle_proximal", "index_proximal",
                                                     "thumb_proximal_pitch", "thumb_proximal_yaw")]}
STEP = 0.05              # m per f / b key press
WALK_SPEED = 0.25        # m/s, how fast the sim robot "walks" towards / away from the table
ARM_RATE_LIMIT = 4.0     # rad/s per joint, like the soft start of xr_teleoperate's arm controller


def to_norm(q):
    return np.array([np.clip((hi - v) / (hi - lo), 0.0, 1.0) for v, (lo, hi) in zip(q, INSPIRE_RANGE)])


# ------------------------------------------------------------------ keys (same as teleop_hand_and_arm.py)
class Keys:
    def __init__(self):
        self.start = self.stop = self.rec_toggle = self.reset = False
        self.step = 0.0          # metres still to move towards (+) / away from (-) the table; consumed by the main loop

    def on_press(self, key):
        if key == "r":
            self.start = True
            print("[r] following your hands now (waiting for hand data from the headset ...)", flush=True)
        elif key == "q":
            self.start, self.stop = False, True
            print("[q] quitting", flush=True)
        elif key == "s":
            if self.start:
                self.rec_toggle = True
            else:
                print("[s] press r first (start following your hands), then s to record", flush=True)
        elif key == "f":
            self.step += STEP
            print(f"[f] step forward {STEP * 100:.0f} cm (towards the table)", flush=True)
        elif key == "b":
            self.step -= STEP
            print(f"[b] step back {STEP * 100:.0f} cm", flush=True)
        elif key == "x":
            self.reset = True
            print("[x] resetting the scene", flush=True)
        else:
            print(f"[keys] {key!r}: r = follow hands, s = start/stop+save recording, f/b = step forward/back, x = reset scene, q = quit", flush=True)

    def listen(self):
        from sshkeyboard import listen_keyboard
        threading.Thread(target=listen_keyboard, daemon=True,
                         kwargs={"on_press": self.on_press, "until": None, "sequential": False}).start()


# ------------------------------------------------------------------ simulated robot behind xr_teleoperate's interfaces
class SimArm:
    """What arm_ctrl is on the real robot: current q/dq, and a rate-limited target setter."""

    def __init__(self, m, d, ctl):
        self.m, self.d, self.ctl = m, d, ctl
        self.qa = [ctl.idx[f"{s}_{j}_joint"][0] for s in rc.SIDES for j in rc.ARM_JOINTS]
        self.va = [ctl.idx[f"{s}_{j}_joint"][1] for s in rc.SIDES for j in rc.ARM_JOINTS]

    def q(self):
        return self.d.qpos[self.qa].copy()

    def dq(self):
        return self.d.qvel[self.va].copy()

    def target(self):
        return np.concatenate([self.ctl.arm(s) for s in rc.SIDES])

    def command(self, q_target, dt):
        cur = self.target()
        new = cur + np.clip(np.asarray(q_target) - cur, -ARM_RATE_LIMIT * dt, ARM_RATE_LIMIT * dt)
        self.ctl.set_arm("left", new[:7])
        self.ctl.set_arm("right", new[7:])


class SimHands:
    """Inspire hands: retarget the tracked hands with xr_teleoperate's dex-retargeting config, drive the sim joints."""

    def __init__(self, m, d, ctl, retarget=True):
        self.m, self.d, self.ctl = m, d, ctl
        if retarget:      # xr_teleoperate's dex-retargeting, only needed for hand tracking
            from teleop.robot_control.hand_retargeting import HandRetargeting, HandType
            self.rt = HandRetargeting(HandType.INSPIRE_HAND)
        self.names = INSPIRE_JOINTS
        for side in rc.SIDES:
            for n in self.names[side]:
                if n not in ctl.idx:
                    sys.exit(f"hand joint {n} is not an actuated joint of this model (is robot.ee an inspire hand?)")
        self.lim = {s: np.array([m.jnt_range[m.joint(n).id] for n in self.names[s]]) for s in rc.SIDES}

    def retarget(self, left_pos, right_pos):
        """25x3 hand joint positions (per hand) -> six joint angles per hand (rad, xr_teleoperate order)."""
        rt = self.rt
        l = left_pos[rt.left_indices[1, :]] - left_pos[rt.left_indices[0, :]]
        r = right_pos[rt.right_indices[1, :]] - right_pos[rt.right_indices[0, :]]
        ql = rt.left_retargeting.retarget(l)[rt.left_dex_retargeting_to_hardware]
        qr = rt.right_retargeting.retarget(r)[rt.right_dex_retargeting_to_hardware]
        return np.asarray(ql, float), np.asarray(qr, float)

    def command(self, ql, qr):
        for side, q in (("left", ql), ("right", qr)):
            for n, v, (lo, hi) in zip(self.names[side], q, self.lim[side]):
                self.ctl.target[n] = float(np.clip(v, lo, hi))

    def state(self):
        out = []
        for side in rc.SIDES:
            out.append(to_norm([self.d.qpos[self.ctl.idx[n][0]] for n in self.names[side]]))
        return out


# ------------------------------------------------------------------ operator sources
class FakeTele:
    """Synthetic operator for testing without a headset: the wrists make slow circles around where they are now,
    the hands open and close. Produces the same fields as TeleVuerWrapper.get_tele_data()."""

    def __init__(self, ik, arm, seed=0):
        import pinocchio as pin
        self.pin, self.ik, self.arm = pin, ik, arm
        self.rng = np.random.default_rng(seed)
        self.t0 = time.time()
        self.ph = self.rng.uniform(0, 2 * np.pi, 4)
        self.amp = self.rng.uniform(0.02, 0.05, 2)
        self.base = None
        hand = np.zeros((25, 3))                       # a flat hand, fingers along +x (smoke-test data only)
        for f, y in zip((5, 10, 15, 20), (0.03, 0.01, -0.01, -0.03)):
            for k in range(5):
                hand[f + k] = [0.03 + 0.03 * k, y, 0.0]
        for k in range(4):                              # thumb joints 1-4
            hand[1 + k] = [0.02 + 0.025 * k, 0.05 + 0.01 * k, 0.0]
        self.open_hand = hand
        self.closed = hand.copy()
        self.closed[:, 0] *= 0.45

    def _ee_pose(self, q):
        pin, model = self.pin, self.ik.reduced_robot.model
        data = model.createData()
        pin.framesForwardKinematics(model, data, q)
        out = []
        for name in ("L_ee", "R_ee"):
            out.append(data.oMf[model.getFrameId(name)].homogeneous.copy())
        return out

    def get_tele_data(self):
        from types import SimpleNamespace
        if self.base is None:
            self.base = self._ee_pose(self.arm.q())
        t = time.time() - self.t0
        poses = []
        for i, T in enumerate(self.base):
            T = T.copy()
            T[0, 3] += self.amp[i] * np.sin(0.8 * t + self.ph[i])
            T[2, 3] += self.amp[i] * np.cos(0.6 * t + self.ph[i + 2])
            poses.append(T)
        close = 0.5 * (1 + np.sin(0.5 * t))
        hand = self.open_hand * (1 - close) + self.closed * close
        return SimpleNamespace(left_wrist_pose=poses[0], right_wrist_pose=poses[1], left_hand_pos=hand,
                               right_hand_pos=hand, motion_data_ready=True)

    def render_to_xr(self, img):
        pass

    def close(self):
        pass


class FakeController:
    """Synthetic Quest controllers for testing without a headset: a scripted sequence that exercises every control."""
    SCRIPT = [  # (seconds, what)
        (2.5, {}),
        (1.5, {"R": {"stick": (0, -1)}}),                                   # right stick up: hand up
        (1.0, {"L": {"stick": (0, -1)}}),                                   # left stick up
        (1.0, {"R": {"stick": (1, 0)}}),                                    # right stick right: elbow out
        (0.3, {"R": {"click": True}, "L": {"click": True}}),                # click: both arms to the reach layer
        (1.2, {"R": {"stick": (0, -1)}, "L": {"stick": (0, -1)}}),          # reach layer: both hands forward
        (1.2, {"R": {"grip": True, "stick": (0, -1)}, "L": {"grip": True, "stick": (0, 1)}}),      # grip layer: pitch the palms
        (1.2, {"R": {"grip": True, "stick": (1, 0)}, "L": {"grip": True, "stick": (-1, 0)}}),      # grip layer: yaw the palms
        (1.2, {"R": {"grip": True, "a": True}, "L": {"grip": True, "a": True}}),                   # grip + A/X: roll palms down
        (0.3, {"R": {"click": True}, "L": {"click": True}}),                # back to the base layer
        (1.2, {"R": {"trig": 1.0}, "L": {"trig": 1.0}}),                    # triggers: close the hands
        (0.3, {"R": {"a": True}}),                                          # A: faster
        (1.2, {"R": {"b": True}, "L": {"stick": (0, -1)}}),                 # B + left stick up: walk forward
        (1.2, {"L": {"b": True}, "R": {"stick": (1, 0)}}),                  # Y + right stick right: turn
        (1.6, {"R": {"grip": True}, "L": {"grip": True}}),                  # both grips idle: back to the ready pose
    ]

    def __init__(self):
        self.t0 = time.time()

    def get_tele_data(self):
        from types import SimpleNamespace
        t = (time.time() - self.t0) % sum(d for d, _ in self.SCRIPT)
        for dur, act in self.SCRIPT:
            if t < dur:
                break
            t -= dur
        out = {"motion_data_ready": True}
        for side, key in (("left", "L"), ("right", "R")):
            a = act.get(key, {})
            out.update({f"{side}_ctrl_thumbstickValue": np.array(a.get("stick", (0.0, 0.0)), float),
                        f"{side}_ctrl_thumbstick": a.get("click", False),
                        f"{side}_ctrl_triggerValue": 10.0 - 10.0 * a.get("trig", 0.0),
                        f"{side}_ctrl_squeeze": a.get("grip", False), f"{side}_ctrl_squeezeValue": 1.0 if a.get("grip") else 0.0,
                        f"{side}_ctrl_aButton": a.get("a", False), f"{side}_ctrl_bButton": a.get("b", False)})
        return SimpleNamespace(**out)

    def render_to_xr(self, img):
        pass

    def close(self):
        pass


def idle_inputs(td, controller_mode):
    """A copy of the tele data with every stick and button released (used while the headset is disconnected)."""
    from types import SimpleNamespace
    d = dict(vars(td)) if hasattr(td, "__dict__") else {k: getattr(td, k) for k in dir(td) if not k.startswith("_")}
    for side in ("left", "right"):
        d.update({f"{side}_ctrl_thumbstickValue": np.zeros(2), f"{side}_ctrl_thumbstick": False,
                  f"{side}_ctrl_triggerValue": 10.0, f"{side}_ctrl_squeeze": False, f"{side}_ctrl_squeezeValue": 0.0,
                  f"{side}_ctrl_aButton": False, f"{side}_ctrl_bButton": False})
    return SimpleNamespace(**d)


class Heartbeat:
    """Detects a dropped headset connection. televuer keeps the last stick / hand values after the Quest disconnects (sleep,
    taking it off, Wi-Fi drop, closing the page), so without this the robot would keep following frozen inputs. The headset
    streams its head pose all the time, so a head pose that stops changing means the link is gone."""

    def __init__(self, tele, timeout=1.0):
        self.tele, self.timeout = tele, timeout
        self.last = None
        self.t_change = time.time()
        self.alive_msg_shown = True

    def alive(self):
        tv = getattr(self.tele, "tvuer", None)
        if tv is None:                       # the synthetic operators have no headset
            return True
        try:
            pose = np.array(tv.head_pose, float).copy()
        except Exception:
            return True
        if self.last is None or not np.array_equal(pose, self.last):
            self.last, self.t_change = pose, time.time()
        return time.time() - self.t_change < self.timeout


def laptop_ips():
    """IPv4 addresses of this laptop (the Quest must be on the same network as one of them)."""
    import subprocess
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=3).stdout.split()
    except Exception:
        out = []
    ips = [i for i in out if i.count(".") == 3 and not i.startswith(("127.", "172.17."))]
    return ips or ["<laptop-ip>"]


def make_quest(args, display_mode):
    from televuer import TeleVuerWrapper
    return TeleVuerWrapper(use_hand_tracking=(args.input_mode == "hand"), binocular=False, img_shape=IMG_HW, display_mode=display_mode,
                           zmq=True, webrtc=False, webrtc_url=None, arm_reference_mode="head_yaw")


# ------------------------------------------------------------------ scene
def add_head_camera(xml):
    p = HEAD_CAM["pitch"]
    fwd, up = (np.cos(p), 0, -np.sin(p)), (np.sin(p), 0, np.cos(p))
    cam = (f'<camera name="head" pos="{HEAD_CAM["pos"][0]} {HEAD_CAM["pos"][1]} {HEAD_CAM["pos"][2]}" '
           f'xyaxes="0 -1 0 {up[0]:.5f} 0 {up[2]:.5f}" fovy="{HEAD_FOVY}"/>')
    new, n = re.subn(r'(<body name="torso_link"[^>]*>)', lambda mm: mm.group(1) + cam, xml, count=1)
    if n != 1:
        sys.exit("could not attach the head camera: no body named torso_link in the model")
    return new


def scene_config(cfg, task):
    sc = dict(cfg["scene"])
    if task == "pickplace":     # the measured scene unchanged; the batt starts outside the bay, standing on the floor
        sc.update(cfg["pickplace"])
        sc["batt_start"] = "upright"
        sc["toe_to_table_edge"] = sc.pop("stand_back")
    return sc


def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    tc = cfg.get("teleop", {})
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", choices=["pickplace", "press"], default="pickplace",
                    help="pickplace: the full-size batt stands outside the bay on the floor next to the table; "
                         "press: soft batt already lies in the bay")
    ap.add_argument("--batt", choices=["rigid", "soft"], default="rigid",
                    help="rigid (default, real time) or soft FEM batt (only for --task press, where it lies in the bay; ~4.6x "
                         "slower than real time, so too slow to teleoperate live)")
    ap.add_argument("--input-mode", choices=["controller", "hand"], default="controller",
                    help="controller (default): Quest controllers, sticks and buttons, see the table printed at start; "
                         "hand: Quest hand tracking, your hands drive the robot's hands directly")
    ap.add_argument("--no-auto-start", dest="auto_start", action="store_false",
                    help="controller mode normally starts by itself when the headset's controller data arrives; with this flag you press r")
    ap.add_argument("--stand-back", type=float, default=None, metavar="METRES",
                    help="stand the robot this far back from the table edge (default: scene.toe_to_table_edge, 0 = toes at the "
                         "edge). Further back = the head camera sees more of the bay and the batt, but the palms reach less far into the bay")
    ap.add_argument("--frequency", type=float, default=tc.get("frequency", 30))
    ap.add_argument("--display-mode", choices=["immersive", "ego", "pass-through"], default=tc.get("display_mode", "immersive"))
    ap.add_argument("--no-viewer", action="store_true", help="no desktop window (the headset still shows the robot's view)")
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--task-dir", default=str(Path(tc.get("data_root", "~/datasets/g1_insulation_sim")).expanduser()))
    ap.add_argument("--task-name", default=tc.get("task_name", "insulate_bay"))
    ap.add_argument("--task-goal", default=tc.get("task_goal", ""))
    ap.add_argument("--task-desc", default=tc.get("task_desc", ""))
    ap.add_argument("--task-steps", default=tc.get("task_steps", ""))
    ap.add_argument("--fake-tele", action="store_true", help="synthetic operator instead of the Quest (pipeline test)")
    ap.add_argument("--episodes", type=int, default=0, help="--fake-tele: stop after this many episodes")
    ap.add_argument("--episode-seconds", type=float, default=8.0, help="--fake-tele: length of each episode")
    a = ap.parse_args()

    if a.task == "pickplace" and a.batt == "soft":
        sys.exit("a soft batt cannot stand upright in the sim (it slumps flat within seconds): use --batt rigid for pickplace, "
                 "or --task press for the soft batt lying in the bay")
    xr_root = Path(cfg["paths"]["xr_teleoperate"]).expanduser()
    sys.path.insert(0, str(xr_root))
    os.chdir(xr_root / "teleop")                     # xr_teleoperate loads its models by relative path
    from teleop.robot_control.robot_arm_ik import G1_29_ArmIK
    from teleop.utils.episode_writer import EpisodeWriter

    hand = ins.hand_from_cfg(cfg)
    if hand != "inspire":
        sys.exit("teleop_sim.py supports the Inspire hands (robot.ee: inspire_* in configs/task.yaml)")
    ins.use_hand(hand)
    sc = scene_config(cfg, a.task)
    if a.stand_back is not None:
        sc["toe_to_table_edge"] = a.stand_back
    kin = rc.Robot(rc.build_scene(sc).compile())
    xml = add_head_camera(ins.build_xml(sc, kin.pelvis_z, a.batt == "rigid", hand, with_base=True))
    (REPO / "sim" / "_last_scene.xml").write_text(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    ctl = ins.Controller(m, d, kin.home, kin)

    controller_mode = a.input_mode == "controller"
    geo = rc.geometry(sc)
    ix = {n: m.jnt_qposadr[m.joint(n).id] for n in ("base_x", "base_y", "base_yaw")}
    base_t = np.zeros(3)          # where the robot is told to stand: world x, y, yaw (the sim's walking)
    st = {"scheme_on": False, "walk": (0.0, 0.0, 0.0), "hud": None}
    headset_ok = True

    def reset_scene():
        """Arms hang at the sides (the pose xr_teleoperate starts from), batt back at its start position."""
        base_t[:] = 0.0
        st["scheme_on"], st["walk"], st["hud"] = False, (0.0, 0.0, 0.0), None
        mujoco.mj_resetData(m, d)
        ctl.__init__(m, d, kin.home, kin)
        mujoco.mj_forward(m, d)
        for _ in range(250):
            ctl.apply(); mujoco.mj_step(m, d)

    reset_scene()
    arm, hands = SimArm(m, d, ctl), SimHands(m, d, ctl, retarget=not controller_mode)
    ik = None if controller_mode else G1_29_ArmIK()
    scheme = cc.ControllerScheme(kin, cfg["controls"]) if controller_mode else None
    renderer = mujoco.Renderer(m, *IMG_HW)
    dt_tick = 1.0 / a.frequency
    n_sub = max(1, int(round(dt_tick / m.opt.timestep)))
    print(f"task {a.task}, batt {a.batt}, {m.nflex} flex bodies, {n_sub} physics steps per {a.frequency:g} Hz tick")

    def head_image():
        renderer.update_scene(d, camera="head")
        return np.ascontiguousarray(renderer.render()[..., ::-1])      # RGB -> BGR, as the real image client delivers

    keys = Keys()
    hb = None
    tele = (FakeController() if controller_mode else FakeTele(ik, arm)) if a.fake_tele else make_quest(a, a.display_mode)
    if a.fake_tele:
        keys.start = True
    else:
        keys.listen()
        print("-" * 64)
        print("Quest browser: open one of these (the part after ?ws= is required, else you only see an empty grid),")
        print("then accept the certificate warning, tap 'Virtual Reality' and allow hand tracking:")
        for ip in laptop_ips():
            print(f"    https://{ip}:8012/?ws=wss://{ip}:8012")
        print("Controls (type in THIS terminal; keys are not echoed, but each prints a line):")
        print("  r  start (controller mode starts by itself)   s  start / stop+save an episode   x  reset scene   q  quit")
        print("  f  step forward 5 cm (towards the table)   b  step back 5 cm")
        if controller_mode:
            print("Quest controllers (the headset only shows the camera + an overlay; its pose is not used):")
            print("  STICK (each arm):  base layer  up/down = hand up/down, left/right = elbow out/in")
            print("                     stick CLICK toggles  base <-> reach layer:  up/down = hand forward/back, left/right = sideways")
            print("  GRIP held:         up/down = palm pitch, left/right = palm yaw;  A/X = roll palm down, B/Y = roll back")
            print("  TRIGGER = close that hand      A = faster, X = slower (without grip)")
            print("  both GRIPS, nothing else, 1 s = both hands back to the ready pose")
            print("  walking: hold B + LEFT stick (forward/back, sideways);  hold Y + RIGHT stick (left/right = turn)")
        if not controller_mode:
            print("Hands: arms follow your wrists, fingers follow your fingers.")
        print("-" * 64)
    hb = Heartbeat(tele)
    recorder = None
    if a.record:
        recorder = EpisodeWriter(task_dir=os.path.join(a.task_dir, a.task_name), task_goal=a.task_goal, task_desc=a.task_desc,
                                 task_steps=a.task_steps, frequency=a.frequency, image_size=[IMG_HW[1], IMG_HW[0]],
                                 rerun_log=False)
        print(f"recording to {os.path.join(a.task_dir, a.task_name)}")

    viewer = None
    if not a.no_viewer:
        from mujoco import viewer as mjviewer
        viewer = mjviewer.launch_passive(m, d)
        viewer.cam.lookat[:] = [rc.geometry(sc)["bay_x0"] + 0.15, 0, 0.8]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.0, 215, -25

    recording, ep_done, ep_t0 = False, 0, 0.0
    ee_action = [np.ones(6), np.ones(6)]
    lag_warned, n_ticks, sim_t0 = False, 0, time.time()
    last_wait_msg, tracking_seen, last_status = 0.0, False, 0.0
    try:
        while not keys.stop and (viewer is None or viewer.is_running()):
            t_start = time.time()
            if keys.reset:
                keys.reset = False
                reset_scene()
            if a.fake_tele and a.record and not recording and recorder.is_ready():
                keys.rec_toggle = True
            if a.fake_tele and recording and time.time() - ep_t0 > a.episode_seconds:
                keys.rec_toggle = True

            yaw = float(d.qpos[ix["base_yaw"]])
            if keys.step:                                   # f / b keys: a 5 cm step along the robot's heading
                base_t[0] += keys.step * np.cos(yaw); base_t[1] += keys.step * np.sin(yaw)
                keys.step = 0.0
            vx, vy, wz = st["walk"]
            base_t[0] += (vx * np.cos(yaw) - vy * np.sin(yaw)) * dt_tick
            base_t[1] += (vx * np.sin(yaw) + vy * np.cos(yaw)) * dt_tick
            base_t[2] += wz * dt_tick
            actual = np.array([d.qpos[ix[n]] for n in ("base_x", "base_y", "base_yaw")])
            base_t[:] = np.clip(base_t, actual - np.array([0.08, 0.08, 0.3]), actual + np.array([0.08, 0.08, 0.3]))   # no wind-up against the table
            for n, v in zip(("base_x", "base_y", "base_yaw"), base_t):
                ctl.target[n] = float(v)

            img = head_image()
            if controller_mode and cfg["controls"].get("hud", True) and st["hud"] is not None:
                tele.render_to_xr(cc.draw_hud(img, st["hud"], recording, headset_ok))      # the recorded image stays clean
            else:
                tele.render_to_xr(img)

            if keys.rec_toggle:
                keys.rec_toggle = False
                if recorder is None:
                    print("recording is off: start with --record")
                elif not recording:
                    if recorder.create_episode():
                        recording, ep_t0 = True, time.time()
                        print("● recording episode")
                else:
                    recording = False
                    recorder.save_episode()
                    ep_done += 1
                    print(f"■ episode saved ({ep_done} this session)")
                    if not a.fake_tele:
                        reset_scene()           # sim: the scene resets after every episode (batt back to its start)
                    elif a.episodes and ep_done >= a.episodes:
                        break
                    else:
                        reset_scene()

            td = tele.get_tele_data()
            sol_q = arm.target()
            headset_ok = hb.alive()
            if not headset_ok:
                if hb.alive_msg_shown:
                    hb.alive_msg_shown = False
                    print("HEADSET DISCONNECTED (no data for 1 s): inputs are frozen to zero. In the Quest browser reload the page "
                          "(same URL, with ?ws=wss://...) and tap Virtual Reality again; the sim keeps running.", flush=True)
                td = idle_inputs(td, controller_mode)
            elif not hb.alive_msg_shown:
                hb.alive_msg_shown = True
                print("headset reconnected", flush=True)
            if (controller_mode and a.auto_start and not a.fake_tele and not keys.start and headset_ok
                    and getattr(td, "motion_data_ready", False)):
                keys.start = True
                print("[auto-start] controller data is arriving: starting without the keyboard", flush=True)
            st["walk"] = (0.0, 0.0, 0.0)          # walking only while the buttons are held (set again below)
            if keys.start and not td.motion_data_ready and time.time() - last_wait_msg > 3.0:
                last_wait_msg = time.time()
                print(("no controller data from the headset yet: pick the controllers up and press any button; hand tracking "
                       "should be off for this mode" if controller_mode else
                       "no hand data from the headset yet: put the controllers down, hold your hands up in front of you "
                       "and make sure hand tracking is on (Quest settings > Movement tracking)"), flush=True)
            if keys.start and td.motion_data_ready and not tracking_seen:
                tracking_seen = True
                print("controller data is arriving: the arms move to the ready pose, then follow the sticks" if controller_mode else
                      "hand data is arriving: the robot arms follow your hands", flush=True)
            if controller_mode and keys.start and td.motion_data_ready:
                if not st["scheme_on"]:
                    st["scheme_on"] = True
                    scheme.reset({"left": arm.target()[:7], "right": arm.target()[7:]})
                on_table = abs(base_t[1]) < (sc["bay_width"] + 2 * sc["frame_width"]) / 2 and abs(base_t[2]) < 0.6
                table = {"edge_x": geo["table_edge_x"] - float(d.qpos[ix["base_x"]]), "rim_z": sc["element_top"]} if on_table else None
                cmd = scheme.update(cc.inputs_from_tele(td, cfg["controls"]["deadzone"]), dt_tick, table)
                sol_q = cmd.q
                arm.command(sol_q, dt_tick)
                hands.command(cmd.hand_q["left"], cmd.hand_q["right"])
                ee_action = [to_norm(cmd.hand_q["left"]), to_norm(cmd.hand_q["right"])]
                st["walk"], st["hud"] = cmd.walk, cmd.hud
                if cmd.status and time.time() - last_status > 1.0:
                    last_status = time.time()
                    print(cmd.status, flush=True)
            elif keys.start and td.motion_data_ready:
                sol_q, _ = ik.solve_ik(td.left_wrist_pose, td.right_wrist_pose, arm.q(), arm.dq())
                arm.command(sol_q, dt_tick)
                ql, qr = hands.retarget(td.left_hand_pos, td.right_hand_pos)
                hands.command(ql, qr)
                ee_action = [to_norm(ql), to_norm(qr)]

            if recording:
                q = arm.q()
                st_l, st_r = hands.state()
                colors = {"color_0": img}
                states = {"left_arm": {"qpos": q[:7].tolist(), "qvel": [], "torque": []},
                          "right_arm": {"qpos": q[7:].tolist(), "qvel": [], "torque": []},
                          "left_ee": {"qpos": st_l.tolist(), "qvel": [], "torque": []},
                          "right_ee": {"qpos": st_r.tolist(), "qvel": [], "torque": []},
                          "body": {"qpos": []}}
                actions = {"left_arm": {"qpos": np.asarray(sol_q)[:7].tolist(), "qvel": [], "torque": []},
                           "right_arm": {"qpos": np.asarray(sol_q)[7:].tolist(), "qvel": [], "torque": []},
                           "left_ee": {"qpos": ee_action[0].tolist(), "qvel": [], "torque": []},
                           "right_ee": {"qpos": ee_action[1].tolist(), "qvel": [], "torque": []},
                           "body": {"qpos": []}}
                recorder.add_item(colors=colors, depths={}, states=states, actions=actions)

            for _ in range(n_sub):
                ctl.apply()
                mujoco.mj_step(m, d)
            if viewer is not None:
                viewer.sync()

            n_ticks += 1
            spare = dt_tick - (time.time() - t_start)
            if spare > 0:
                time.sleep(spare)
            if not lag_warned and n_ticks == 30 and (time.time() - sim_t0) > 1.25 * n_ticks * dt_tick:
                lag_warned = True
                print(f"warning: the sim runs {(time.time() - sim_t0) / (n_ticks * dt_tick):.1f}x slower than real time. "
                      "Use --batt rigid, --no-viewer, or a lower --frequency.")
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        try:
            if recorder is not None:
                recorder.close()
        except Exception as e:
            print("recorder:", e)
        try:
            tele.close()
        except Exception:
            pass
        if viewer is not None:
            viewer.close()
        print("done", flush=True)
        sys.stdout.flush(); sys.stderr.flush()
        os._exit(0)      # televuer's helper processes and the key listener thread do not exit on their own


if __name__ == "__main__":
    main()
