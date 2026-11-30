#!/usr/bin/env python3
"""Live digital twin of the real G1 (29 DoF + Inspire hands) in the MuJoCo insulation scene (table, bay, batt).

Real -> twin (always): all 29 joint angles, pelvis orientation (IMU) and both Inspire hands are read from DDS
(rt/lowstate, rt/inspire/state) and shown in the scene. The feet stay planted where the scene puts the robot,
so the pelvis height follows the knees.

Twin -> real (only with --send-real and after you type `live`): you move the twin's ARMS and HANDS in the
viewer (Control panel sliders on the right, or double-click a link and Ctrl+right-drag it) and the real arms
follow through rt/arm_sdk, the channel xr_teleoperate uses with --motion. Unitree's balance controller keeps
running and keeps the legs; legs and waist are never moved by this script (the waist is held where it is,
like xr_teleoperate does). Hands go out on rt/inspire/cmd.

Safety, all on the real side (sender thread, 250 Hz):
  * nothing is published unless --send-real is given; `live` must be typed in the terminal;
  * on `live` the twin's arms are first snapped to the real arms, then arm_sdk's weight ramps 0 -> 1 in 2 s
    while holding the real pose (no jump);
  * the commanded reference moves at most --max-speed rad/s per joint (default 0.6) and stays 0.05 rad inside
    the joint limits; gravity feed-forward from the model, like xr_teleoperate;
  * the twin's arms collide with the table, the batt, the robot's own torso/legs and the other arm, so a pose
    that would hit something cannot be dragged into in the twin;
  * if a real joint lags the reference by > 0.4 rad for 0.3 s (blocked / overloaded) -> FAULT: the
    reference is reset to where the arm is and stops following; type `live` to resume or `stop`;
  * robot state older than 0.25 s -> reference frozen; older than 1 s -> stops publishing;
  * `stop`, `q`, Ctrl+C: arms glide back to the pose they had when `live` started, then the weight ramps
    1 -> 0 in 2 s and the balance controller has the arms again.

Walking (only with --send-real, after typing `walk`): Unitree's own locomotion controller walks and balances;
we only send a velocity (LocoClient.SetVelocity, like xr_teleoperate's controller mode). Keys in the VIEWER
window, hold to walk:  Up/Down = forward/back,  Left/Right = sideways,  , / . = turn left/right,  SPACE = stop.
Or in the terminal: `move <vx> <vy> <yaw_rate> <seconds>` (max 3 s), `halt`. Every command expires after 0.5 s,
so the robot stops by itself if this program stops. Speeds: --walk-speed (0.2 m/s), --turn-speed (0.4 rad/s).
Stops and switches walking off when the robot state is stale or the robot tilts > 12 deg; forward is blocked
when the twin's toes reach the virtual table. The twin moves through the scene with the robot's odometry
(rt/odommodestate); `zero` puts it back on its start spot.

  conda activate tv
  python sim/digital_twin.py                      # mirror only: real -> twin, nothing is sent
  python sim/digital_twin.py --send-real          # also allows `live` (twin -> real)

Terminal commands (type + Enter):  live | stop | edit (move the twin without sending) | mirror | zero (re-zero
yaw and position) | set <joint> <rad> (e.g. `set left_elbow 0.6`, moves the twin's joint target) | walk (keys
on/off) | move <vx> <vy> <wz> <s> | halt | q
"""
import argparse
import os
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import insulation_sim as ins   # noqa: E402  (scene XML)
import reach_check as rc       # noqa: E402  (scene geometry, standing pose)
from teleop_sim import add_head_camera   # noqa: E402  (D435i on torso_link, for the sim camera)

REPO = HERE.parent

# Unitree G1 29-DoF motor order (rt/lowstate motor_state[0..28]) -> model joint names
G1_JOINTS = [f"{s}_{j}_joint" for s in ("left", "right")
             for j in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
G1_JOINTS += ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
G1_JOINTS += [f"{s}_{j}_joint" for s in ("left", "right")
              for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
ARM_IDX = list(range(15, 29))                      # motor indices of both arms
BODY_IDX = list(range(0, 15))                      # legs + waist: always mirrored from the real robot
WEIGHT_IDX = 29                                    # arm_sdk: motor_cmd[29].q = weight of our arm command (0..1)
WEAK = {4, 10, 15, 16, 17, 18, 22, 23, 24, 25}     # xr_teleoperate's gains: weak motors kp 80, wrists 40, rest 300
WRIST = {19, 20, 21, 26, 27, 28}

# Inspire DFX: rt/inspire/* index 0-5 right, 6-11 left; pinky, ring, middle, index, thumb bend, thumb rotation.
# 1 = open, 0 = closed; model joint q = hi - n * (hi - lo) (xr_teleoperate's normalisation).
HAND_NAMES = ("pinky_proximal", "ring_proximal", "middle_proximal", "index_proximal",
              "thumb_proximal_pitch", "thumb_proximal_yaw")
HAND_JOINTS = [f"R_{n}_joint" for n in HAND_NAMES] + [f"L_{n}_joint" for n in HAND_NAMES]
HAND_RANGE = ([(0.0, 1.7)] * 4 + [(0.0, 0.5), (-0.1, 1.3)]) * 2

RAMP_S = 2.0            # arm_sdk weight ramp in / out
LIMIT_MARGIN = 0.05     # rad inside the joint limits
TRACK_ERR = 0.4         # rad: real arm lagging the reference by more than this ...
TRACK_ERR_S = 0.3       # ... for this long -> FAULT
STALE_FREEZE, STALE_STOP = 0.25, 1.0


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def yaw_of(q):
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def hand_norm_to_q(n):
    return np.array([hi - float(np.clip(v, 0, 1)) * (hi - lo) for v, (lo, hi) in zip(n, HAND_RANGE)])


def hand_q_to_norm(q):
    return np.array([float(np.clip((hi - v) / (hi - lo), 0, 1)) for v, (lo, hi) in zip(q, HAND_RANGE)])


# ------------------------------------------------------------------ twin model
def build_twin(sc, kin, keep_batt=False, flat_surface=None):
    """Scene of insulation_sim (rigid batt) with: a free-floating pelvis (pose comes from the real robot),
    position servos on the arm and hand joints only (these are what the viewer sliders move), gravity
    compensation on the arms, and collisions arm <-> torso/legs and left arm <-> right arm."""
    # with_base keeps the pelvis a body (otherwise the URDF import fuses it into the world); swap the sim's
    # walking joints (base_x/base_y/base_yaw) for a free joint
    xml = add_head_camera(ins.build_xml(sc, kin.pelvis_z, rigid_batt=True, hand="inspire", with_base=True))
    spec = mujoco.MjSpec.from_string(xml)
    if not keep_batt and spec.body("batt") is not None:
        spec.delete(spec.body("batt"))      # the real batt's position is unknown: no virtual batt to bump into
    if flat_surface:     # (width m, height m): flat surface along the bay's FAR long side (28 Nov layout), collidable
        g = rc.geometry(sc)
        x1 = g["table_edge_x"] + sc["bay_length"] + 2 * sc["frame_width"]
        hy = sc["bay_width"] / 2 + sc["frame_width"]
        w, h = flat_surface
        fs = spec.worldbody.add_geom()
        fs.name, fs.type = "flat_surface", mujoco.mjtGeom.mjGEOM_BOX
        fs.pos, fs.size = [x1 + w / 2, g.get("shift_y", 0.0), h / 2], [w / 2, hy, h / 2]
        fs.rgba, fs.contype, fs.conaffinity = [0.55, 0.55, 0.6, 1], 1, 3
    pelvis = spec.body("pelvis")
    for j in list(pelvis.joints):
        spec.delete(j)
    pelvis.add_freejoint().name = "floating_base"
    for a in list(spec.actuators):
        spec.delete(a)
    m0 = spec.compile()

    def under(root):     # body names in the subtree of root
        rid = m0.body(root).id
        out = set()
        for b in range(m0.nbody):
            p = b
            while p > 0 and p != rid:
                p = m0.body_parentid[p]
            if p == rid:
                out.add(m0.body(b).name)
        return out

    left, right = under("left_elbow_link"), under("right_elbow_link")
    arm_all = under("left_shoulder_pitch_link") | under("right_shoulder_pitch_link")
    # collision bits: 1 scene, 2 robot (vs scene), 4 robot body, 8 left forearm+hand, 16 right forearm+hand
    for g in spec.geoms:
        if g.contype != 2:
            continue
        bname = g.parent.name if hasattr(g, "parent") and g.parent is not None else ""
        if bname in left:
            g.contype, g.conaffinity = 2 | 8, 1 | 4 | 16
        elif bname in right:
            g.contype, g.conaffinity = 2 | 16, 1 | 4
        elif bname not in arm_all:      # pelvis, legs, waist, torso, head (shoulder/upper arm: scene only)
            g.contype, g.conaffinity = 2 | 4, 1
    for b in arm_all:
        spec.body(b).gravcomp = 1.0
    kp_kd = {}
    for i in ARM_IDX:
        kp_kd[G1_JOINTS[i]] = (40.0, 1.5) if i in WRIST else (80.0, 3.0)
    for n in HAND_JOINTS:
        kp_kd[n] = (5.0, 0.2)
    for n, (kp, kd) in kp_kd.items():
        lo, hi = m0.jnt_range[m0.joint(n).id]
        a = spec.add_actuator()
        a.name, a.target, a.trntype = n, n, mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype, a.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
        a.gainprm[0] = kp
        a.biasprm[0], a.biasprm[1], a.biasprm[2] = 0.0, -kp, -kd
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.ctrlrange = [lo, hi]
    m = spec.compile()
    return m, spec


class Twin:
    def __init__(self, sc, kin, keep_batt=False, flat_surface=None):
        self.m, _ = build_twin(sc, kin, keep_batt, flat_surface)
        m = self.m
        self.d = mujoco.MjData(m)
        missing = [n for n in G1_JOINTS + HAND_JOINTS if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) < 0]
        if missing:
            sys.exit(f"model lacks joints {missing}")
        self.qa = np.array([m.joint(n).qposadr[0] for n in G1_JOINTS])
        self.va = np.array([m.joint(n).dofadr[0] for n in G1_JOINTS])
        fj = m.joint("floating_base")
        self.base_q, self.base_v = fj.qposadr[0], fj.dofadr[0]
        self.act = {m.actuator(a).name: a for a in range(m.nu)}
        self.arm_act = np.array([self.act[G1_JOINTS[i]] for i in ARM_IDX])
        self.hand_act = np.array([self.act[n] for n in HAND_JOINTS])
        self.arm_lim = np.array([m.jnt_range[m.joint(G1_JOINTS[i]).id] for i in ARM_IDX])
        self.ankles = [m.body(f"{s}_ankle_roll_link").id for s in ("left", "right")]
        # reference: where the ankles are in the scene's standing pose (feet planted there)
        d = self.d
        d.qpos[self.base_q:self.base_q + 7] = [0, 0, kin.pelvis_z, 1, 0, 0, 0]
        for i, n in enumerate(G1_JOINTS):
            d.qpos[self.qa[i]] = kin.home[kin.m.joint(n).qposadr[0]]
        mujoco.mj_kinematics(m, d)
        self.ankle_ref = np.mean([d.xpos[b] for b in self.ankles], axis=0)
        self.ankle_ref[2] = min(d.xpos[b][2] for b in self.ankles)
        d.ctrl[self.arm_act] = d.qpos[self.qa[ARM_IDX]]
        d.ctrl[self.hand_act] = hand_norm_to_q(np.ones(12))
        mujoco.mj_forward(m, d)
        self.yaw0 = None
        self.anchor = None      # (twin pelvis xy, odometry xy, odometry yaw) at the start / after `zero`
        self.spots = {"near": (self.ankle_ref[0], self.ankle_ref[1], 0.0)}
        self.start = self.spots["near"]   # where the feet are (x, y) and which way the robot faces (yaw) at the anchor

    def add_far_spot(self, surface_far_x):
        """Mark A for slide_in: behind the flat surface (outer edge at surface_far_x), facing the bay (-x)."""
        gap = (self.ankle_ref[0] - self.near_edge_x) if hasattr(self, "near_edge_x") else -0.19
        self.spots["far"] = (surface_far_x - gap, self.ankle_ref[1], np.pi)

    def go_spot(self, name):
        self.start = self.spots[name]
        self.yaw0, self.anchor = None, None

    def set_body(self, q29, quat, include_arms, odom=None):
        """Real pose -> twin: base orientation + legs/waist (and the arms in mirror mode); feet planted.
        odom = (xy, yaw) of the robot's odometry: the twin then walks through the scene with the robot."""
        m, d = self.m, self.d
        if self.yaw0 is None:
            self.yaw0, self.anchor = yaw_of(quat), None
        h = (self.start[2] - self.yaw0) / 2
        qb = quat_mul([np.cos(h), 0, 0, np.sin(h)], quat)
        idx = list(range(29)) if include_arms else BODY_IDX
        d.qpos[self.qa[idx]] = q29[idx]
        d.qvel[self.va[idx]] = 0
        d.qpos[self.base_q + 3:self.base_q + 7] = qb / np.linalg.norm(qb)
        d.qpos[self.base_q:self.base_q + 3] = [0, 0, 1.0]
        mujoco.mj_kinematics(m, d)
        mid = np.mean([d.xpos[b] for b in self.ankles], axis=0)
        low = min(d.xpos[b][2] for b in self.ankles)
        xy = np.array([self.start[0] - mid[0], self.start[1] - mid[1]])
        if odom is not None:
            if self.anchor is None:
                self.anchor = (xy.copy(), np.array(odom[0][:2]), float(odom[1]))
            xy0, p0, oyaw = self.anchor
            dp = np.array(odom[0][:2]) - p0
            c, sn = np.cos(self.start[2] - oyaw), np.sin(self.start[2] - oyaw)
            xy = xy0 + np.array([c * dp[0] - sn * dp[1], sn * dp[0] + c * dp[1]])
        d.qpos[self.base_q:self.base_q + 3] = [xy[0], xy[1], 1.0 + self.ankle_ref[2] - low]
        d.qvel[self.base_v:self.base_v + 6] = 0
        if include_arms:
            d.ctrl[self.arm_act] = q29[ARM_IDX]

    def arm_q(self):
        return self.d.qpos[self.qa[ARM_IDX]].copy()

    def heading(self):
        """Twin pelvis x, y and yaw in the scene."""
        b = self.base_q
        return self.d.qpos[b], self.d.qpos[b + 1], yaw_of(self.d.qpos[b + 3:b + 7])

    def hand_q(self):
        return np.array([self.d.qpos[self.m.joint(n).qposadr[0]] for n in HAND_JOINTS])

    def snap_arms(self, q14):
        self.d.qpos[self.qa[ARM_IDX]] = q14
        self.d.qvel[self.va[ARM_IDX]] = 0
        self.d.ctrl[self.arm_act] = q14

    def self_contacts(self):
        """Robot-robot and robot-scene contacts touching an arm (names), for warnings."""
        m, d = self.m, self.d
        out = set()
        for c in d.contact[:d.ncon]:
            b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
            if any(k in b1 + b2 for k in ("elbow", "wrist", "L_", "R_", "hand")):
                out.add(f"{b1}<->{b2 or 'scene'}")
        return out


# ------------------------------------------------------------------ real robot link
class RealLink:
    def __init__(self, iface, domain, send):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber, ChannelPublisher
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, LowCmd_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorStates_, MotorCmds_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_, unitree_go_msg_dds__MotorCmd_
        from unitree_sdk2py.utils.crc import CRC
        ChannelFactoryInitialize(domain, iface)
        self.lock = threading.Lock()
        self.low, self.low_t, self.hand, self.hand_t = None, 0.0, None, 0.0
        self.sub_low = ChannelSubscriber("rt/lowstate", LowState_)
        self.sub_low.Init(self._on_low, 10)
        self.sub_hand = ChannelSubscriber("rt/inspire/state", MotorStates_)
        self.sub_hand.Init(self._on_hand, 10)
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
        self.odom_xy, self.odom_t = None, 0.0
        self.sub_odom = ChannelSubscriber("rt/odommodestate", SportModeState_)
        self.sub_odom.Init(self._on_odom, 10)
        self.send = send
        if send:
            self.pub_arm = ChannelPublisher("rt/arm_sdk", LowCmd_)
            self.pub_arm.Init()
            self.pub_hand = ChannelPublisher("rt/inspire/cmd", MotorCmds_)
            self.pub_hand.Init()
            self.crc = CRC()
            self.new_lowcmd = unitree_hg_msg_dds__LowCmd_
            self.hand_msg = MotorCmds_()
            self.hand_msg.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(12)]

    def _on_low(self, msg):
        s = {"q": np.array([msg.motor_state[i].q for i in range(29)]),
             "temp": np.array([max(msg.motor_state[i].temperature) for i in range(29)]),
             "quat": np.array(msg.imu_state.quaternion, float), "rpy": np.array(msg.imu_state.rpy, float),
             "mode_machine": msg.mode_machine}
        with self.lock:
            self.low, self.low_t = s, time.time()

    def _on_hand(self, msg):
        n = np.array([s.q for s in msg.states][:12], float)
        with self.lock:
            self.hand, self.hand_t = n, time.time()

    def _on_odom(self, msg):
        o = (np.array(msg.position[:2], float), float(msg.imu_state.rpy[2]))
        with self.lock:
            self.odom_xy, self.odom_t = o, time.time()

    def odom(self):
        """(xy, yaw) of the robot's odometry, None if not fresh."""
        with self.lock:
            return self.odom_xy if time.time() - self.odom_t < 0.5 else None

    def state(self):
        with self.lock:
            return self.low, time.time() - self.low_t, self.hand, time.time() - self.hand_t

    def send_hands(self, norm12):
        for i in range(12):
            self.hand_msg.cmds[i].q = float(np.clip(norm12[i], 0.0, 1.0))
        self.pub_hand.Write(self.hand_msg)


class ArmSender(threading.Thread):
    """rt/arm_sdk publisher, 250 Hz. States: idle -> ramp_in -> follow (<-> fault) -> return -> ramp_out -> idle."""
    DT = 1.0 / 250

    def __init__(self, link, twin, max_speed, tau_scale):
        super().__init__(daemon=True)
        self.link, self.twin = link, twin
        self.vmax, self.tau_scale = max_speed, tau_scale
        self.m = twin.m
        self.dff = mujoco.MjData(self.m)        # own MjData for the gravity feed-forward (thread-safe)
        self.lock = threading.Lock()
        self.state, self.weight = "idle", 0.0
        self.goal = None                         # 14 arm angles from the twin
        self.hand_goal = None                    # 12 normalised hand values from the twin
        self.ref = None
        self.err = 0.0
        self.err_since = None
        self.events = []                         # messages for the main thread ("fault", ...)
        self.lim = twin.arm_lim + np.array([LIMIT_MARGIN, -LIMIT_MARGIN])
        self.running = True

    # -- called from the main thread
    def start_live(self, low):
        with self.lock:
            q = low["q"]
            if self.state in ("follow", "ramp_in"):
                return "already live"
            if self.state == "fault":
                self.ref, self.goal = q[ARM_IDX].copy(), q[ARM_IDX].copy()
                self.state, self.err_since = "follow", None
                return "resumed from fault"
            msg = self.link.new_lowcmd()
            msg.mode_pr = 0
            msg.mode_machine = low["mode_machine"]
            for i in range(29):     # exactly like xr_teleoperate: every motor locked at its current angle
                msg.motor_cmd[i].mode = 1
                msg.motor_cmd[i].q = float(q[i])
                kp, kd = (40.0, 1.5) if i in WRIST else (80.0, 3.0) if i in WEAK else (300.0, 3.0)
                msg.motor_cmd[i].kp, msg.motor_cmd[i].kd = kp, kd
            msg.motor_cmd[WEIGHT_IDX].q = 0.0
            self.msg = msg
            self.home = q[ARM_IDX].copy()
            self.ref, self.goal = self.home.copy(), self.home.copy()
            self.body_q = q.copy()
            self.t0, self.state, self.weight, self.err_since = time.time(), "ramp_in", 0.0, None
            return "ramping in"

    def hold(self):
        """Freeze the real arms where they are now (BACK button). `live` resumes."""
        low = self.link.state()[0]
        with self.lock:
            if self.state in ("ramp_in", "follow") and low is not None:
                self.ref = low["q"][ARM_IDX].copy()
                self.state = "fault"
                self.events.append("HOLD: real arms frozen where they are. Type `live` to resume, `stop` to release.")
                return True
            return False

    def stop_live(self):
        with self.lock:
            if self.state in ("ramp_in", "follow", "fault"):
                self.state = "return"
                return True
            return False

    def set_goal(self, q14, hand12):
        with self.lock:
            self.goal = np.clip(q14, self.lim[:, 0], self.lim[:, 1])
            self.hand_goal = hand12

    # -- sender thread
    def _tau_ff(self, low, ref):
        d = self.dff
        d.qpos[:] = self.twin.d.qpos             # base orientation + legs/waist (a racy read is harmless here)
        d.qpos[self.twin.qa[ARM_IDX]] = ref
        d.qvel[:] = 0
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)
        out = np.zeros(self.m.nv)
        mujoco.mj_rne(self.m, d, 0, out)
        return out[self.twin.va[ARM_IDX]] * self.tau_scale

    def run(self):
        k = 0
        while self.running:
            t = time.time()
            self._tick(k)
            k += 1
            time.sleep(max(0.0, self.DT - (time.time() - t)))

    def _tick(self, k):
        low, age, _, _ = self.link.state()
        with self.lock:
            st = self.state
            if st == "idle" or low is None:
                return
            if age > STALE_STOP:
                self.state, self.weight = "idle", 0.0
                self.events.append(f"robot state lost for {age:.1f} s: STOPPED publishing (balance controller "
                                   "takes the arms back when arm_sdk goes quiet)")
                return
            q_real = low["q"][ARM_IDX]
            now = time.time()
            step = self.vmax * self.DT
            if st == "ramp_in":
                self.weight = min(1.0, (now - self.t0) / RAMP_S)
                if self.weight >= 1.0:
                    self.state = "follow"
                    self.events.append("LIVE: real arms now follow the twin")
            elif st == "follow" and age < STALE_FREEZE and self.goal is not None:
                self.ref = self.ref + np.clip(self.goal - self.ref, -step, step)
            elif st == "return":
                self.ref = self.ref + np.clip(self.home - self.ref, -step, step)
                if np.abs(self.ref - self.home).max() < 0.01:
                    self.state, self.t0 = "ramp_out", now
            elif st == "ramp_out":
                self.weight = max(0.0, 1.0 - (now - self.t0) / RAMP_S)
            # tracking guard
            self.err = float(np.abs(self.ref - q_real).max())
            if st == "follow":
                if self.err > TRACK_ERR:
                    self.err_since = self.err_since or now
                    if now - self.err_since > TRACK_ERR_S:
                        j = G1_JOINTS[ARM_IDX[int(np.argmax(np.abs(self.ref - q_real)))]]
                        self.ref = q_real.copy()
                        self.state = "fault"
                        self.events.append(f"FAULT: {j} lags the twin by > {TRACK_ERR} rad (blocked?). Holding where "
                                           "the arm is. Type `live` to resume (twin re-syncs) or `stop`.")
                else:
                    self.err_since = None
            ref, w, hand_goal, state = self.ref.copy(), self.weight, self.hand_goal, self.state
        tau = self._tau_ff(low, ref)
        msg = self.msg
        msg.motor_cmd[WEIGHT_IDX].q = float(w)
        for j, i in enumerate(ARM_IDX):
            msg.motor_cmd[i].q, msg.motor_cmd[i].dq, msg.motor_cmd[i].tau = float(ref[j]), 0.0, float(tau[j])
        msg.crc = self.link.crc.Crc(msg)
        self.link.pub_arm.Write(msg)
        if state == "follow" and hand_goal is not None and k % 5 == 0:     # hands at 50 Hz
            self.link.send_hands(hand_goal)
        if state == "ramp_out" and w <= 0.0:
            with self.lock:
                self.state = "idle"
                self.events.append("released: weight 0, balance controller has the arms")


class Walker(threading.Thread):
    """Walking through Unitree's own locomotion controller (it balances and places the feet; we only send a
    velocity, LocoClient.SetVelocity). Each command expires after CMD_S, so the robot stops by itself when
    this program stops sending. Nothing is sent while walking is switched off."""
    HZ = 20
    CMD_S = 0.5             # expiry of each velocity command on the robot
    HOLD_S = 0.6            # a key press counts as held this long (keyboard auto-repeat keeps it alive)
    WALK_FSM = {500, 501}   # locomotion FSM ids where walking is allowed (robot showed 501 on 28 Nov)
    KEYS = {265: (1, 0, 0), 264: (-1, 0, 0),     # Up / Down: forward / back
            263: (0, 1, 0), 262: (0, -1, 0),     # Left / Right: sideways
            44: (0, 0, 1), 46: (0, 0, -1)}       # , / . : turn left / right
    SPACE = 32

    def __init__(self, link, speed, turn):
        super().__init__(daemon=True)
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        self.link = link
        self.scale = np.array([speed, 0.75 * speed, turn])
        self.client = LocoClient()
        self.client.SetTimeout(1.0)
        self.client.Init()
        self.lock = threading.Lock()
        self.enabled = False
        self.key_t = {}
        self.timed = None           # (velocity, end time) from `move`
        self.pad, self.pad_t = np.zeros(3), 0.0   # D-pad / bumpers (fractions of full speed), refreshed every frame
        self.block_fwd = False
        self.cmd = np.zeros(3)
        self.stop_ticks = 0
        self.events = []
        self.running = True

    def enable(self, on):
        if not on:
            self.halt()
            with self.lock:
                self.enabled = False
            return "walking OFF"
        with self.lock:
            self.client.SetTimeout(1.0)
            code, fsm = self.client.GetFsmId()
            self.client.SetTimeout(0.05)
        if code != 0:
            return f"refused: no answer from the locomotion service (code {code})"
        if fsm not in self.WALK_FSM:
            return f"refused: locomotion FSM is {fsm}, not a walking mode {sorted(self.WALK_FSM)}"
        with self.lock:
            self.enabled = True
        return (f"walking ON (FSM {fsm}): hold Up/Down/Left/Right, , . in the viewer; SPACE or `halt` stops. "
                f"max {self.scale[0]:.2f} m/s, turn {self.scale[2]:.2f} rad/s")

    def key(self, keycode):          # viewer thread
        if keycode == self.SPACE:
            self.halt()
        elif keycode in self.KEYS and self.enabled:
            self.key_t[keycode] = time.time()

    def set_pad(self, v):
        self.pad, self.pad_t = np.asarray(v, float), time.time()

    def move(self, v, secs):
        with self.lock:
            if not self.enabled:
                return "walking is OFF: type `walk` first"
            v = np.clip(np.asarray(v, float), -self.scale, self.scale)
            secs = float(np.clip(secs, 0.0, 3.0))
            self.timed = (v, time.time() + secs)
        return f"moving vx {v[0]:+.2f} vy {v[1]:+.2f} wz {v[2]:+.2f} for {secs:.1f} s"

    def halt(self):
        with self.lock:
            self.key_t.clear()
            self.timed = None
            if np.any(self.cmd != 0) or self.enabled:
                self.stop_ticks = 3

    def _send(self, v, dur):
        try:
            self.client.SetVelocity(float(v[0]), float(v[1]), float(v[2]), dur)
        except Exception as e:      # an RPC hiccup must not kill the thread
            self.events.append(f"walk RPC error: {e}")

    def run(self):
        while self.running:
            t = time.time()
            self._tick(t)
            time.sleep(max(0.0, 1.0 / self.HZ - (time.time() - t)))

    def _tick(self, now):
        low, age, _, _ = self.link.state()
        with self.lock:
            v = np.zeros(3)
            if self.enabled:
                for k, t in list(self.key_t.items()):
                    if now - t < self.HOLD_S:
                        v += self.KEYS[k]
                if now - self.pad_t < 0.2:
                    v += self.pad
                v = np.clip(v, -1, 1) * self.scale
                if self.timed is not None:
                    if now < self.timed[1]:
                        v = self.timed[0].copy()
                    else:
                        self.timed = None
                why = None
                if low is None or age > STALE_FREEZE:
                    why = "robot state stale"
                elif np.degrees(np.abs(low["rpy"][:2])).max() > 12:
                    why = "robot tilted > 12 deg"
                if why:
                    self.enabled, self.timed = False, None
                    self.key_t.clear()
                    v[:] = 0
                    self.stop_ticks = 3
                    self.events.append(f"WALK STOPPED and switched off: {why}")
                if self.block_fwd and v[0] > 0:
                    v[0] = 0.0
            moving = np.any(v != 0)
            if moving:
                self.stop_ticks = 3
            send_stop = not moving and self.stop_ticks > 0
            if send_stop:
                self.stop_ticks -= 1
            self.cmd = v
        if moving:
            self._send(v, self.CMD_S)
        elif send_stop:
            self._send(np.zeros(3), self.CMD_S)


class Recorder:
    """Episodes in xr_teleoperate's format (<data_root>/<task>/episode_XXXX/data.json + colors/), 30 Hz, so
    unitree_lerobot's converter (robot type Unitree_G1_Inspire_HeadCam) and ACT training work unchanged.
    state = real arm angles + real hands (0..1), action = the twin's arm angles sent to the robot + hand command,
    image = the robot's head camera (teleimager on PC2), or the twin's head camera with --sim-camera (tests)."""
    HZ = 30

    def __init__(self, data_root, phases, xr_root, img_host, sim_camera, twin):
        """phases = list of task dicts (name, goal, desc, steps); episodes go to <data_root>/<phase name>/, and after
        each SAVED episode the recorder moves on to the next phase (slide_in -> seat_press -> slide_in ...)."""
        sys.path.insert(0, str(xr_root))
        from teleop.utils.episode_writer import EpisodeWriter
        self.twin, self.sim_camera = twin, sim_camera
        self.phases, self.phase_i = phases, 0
        self.writers = {}
        for t in phases:
            d = str(Path(data_root).expanduser() / t["name"])
            self.writers[t["name"]] = EpisodeWriter(task_dir=d, task_goal=t["goal"], task_desc=t["desc"],
                                                    task_steps=t["steps"], frequency=self.HZ, image_size=[640, 480],
                                                    rerun_log=False)
        self.data_root = str(Path(data_root).expanduser())
        self.cam = None
        if sim_camera:
            self.renderer = mujoco.Renderer(twin.m, 480, 640)
        else:
            from teleimager.client import TeleImageClient
            cfg, ok = TeleImageClient.scan(img_host)
            if not ok:
                raise RuntimeError(f"camera server on {img_host} not reachable (robot on? `scripts/robot_services.sh start`)")
            hc = cfg["head_camera"]
            self.cam = TeleImageClient("head_camera", server_host=img_host, zmq_port=hc["zmq_port"], request_bgr=True)
            self.binocular = hc.get("binocular", False)
        self.on, self.t0, self.n, self.next_t = False, 0.0, 0, 0.0
        self.last_frame_t = 0.0

    @property
    def phase(self):
        return self.phases[self.phase_i]["name"]

    @property
    def writer(self):
        return self.writers[self.phase]

    @property
    def task_dir(self):
        return str(Path(self.data_root) / self.phase)

    def set_phase(self, name):
        names = [t["name"] for t in self.phases]
        if self.on:
            return "stop the recording first"
        if name not in names:
            return f"phases are {names}"
        self.phase_i = names.index(name)
        return f"next recording: phase {name}"

    def frame(self):
        if self.sim_camera:
            self.renderer.update_scene(self.twin.d, camera="head")
            return np.ascontiguousarray(self.renderer.render()[..., ::-1])
        f = self.cam.get_frame()
        if f is None or getattr(f, "bgr", None) is None:
            return None
        img = f.bgr
        if self.binocular:
            img = img[:, :img.shape[1] // 2]
        return img

    def start(self):
        if self.on:
            return "already recording"
        if not self.writer.is_ready() or not self.writer.create_episode():
            return "recorder busy (still saving the last episode?)"
        self.on, self.t0, self.n, self.next_t = True, time.time(), 0, time.time()
        return f"REC [{self.phase}] episode {self.writer.episode_id:04d} started"

    def stop(self, keep=True):
        if not self.on:
            return "not recording"
        self.on = False
        self.writer.save_episode()
        ep = Path(self.writer.episode_dir if hasattr(self.writer, "episode_dir") else self.task_dir)
        if not keep:
            return f"episode stopped and will be DISCARDED ({self.n} frames): {ep}  (phase stays {self.phase})"
        msg = f"saved {self.n} frames ({time.time() - self.t0:.1f} s) -> {ep}"
        self.phase_i = (self.phase_i + 1) % len(self.phases)
        return msg + (f"   NEXT PHASE: {self.phase}" if len(self.phases) > 1 else "")

    def tick(self, now, real_q14, hand_state12, goal_q14, hand_goal12):
        """Called from the main loop; adds a frame every 1/30 s while recording. Returns a warning or None."""
        if not self.on or now < self.next_t:
            return None
        self.next_t += 1.0 / self.HZ
        if now - self.next_t > 0.2:                 # fell behind: resync instead of bursting
            self.next_t = now + 1.0 / self.HZ
        img = self.frame()
        if img is None:
            return "no camera frame: frame skipped"
        hs = np.ones(12) if hand_state12 is None else np.asarray(hand_state12, float)
        hg = np.asarray(hand_goal12, float)
        # Inspire order on DDS: right = 0..5, left = 6..11
        states = {"left_arm": {"qpos": list(map(float, real_q14[:7])), "qvel": [], "torque": []},
                  "right_arm": {"qpos": list(map(float, real_q14[7:])), "qvel": [], "torque": []},
                  "left_ee": {"qpos": list(map(float, hs[6:12])), "qvel": [], "torque": []},
                  "right_ee": {"qpos": list(map(float, hs[0:6])), "qvel": [], "torque": []},
                  "body": {"qpos": []}}
        actions = {"left_arm": {"qpos": list(map(float, goal_q14[:7])), "qvel": [], "torque": []},
                   "right_arm": {"qpos": list(map(float, goal_q14[7:])), "qvel": [], "torque": []},
                   "left_ee": {"qpos": list(map(float, hg[6:12])), "qvel": [], "torque": []},
                   "right_ee": {"qpos": list(map(float, hg[0:6])), "qvel": [], "torque": []},
                   "body": {"qpos": []}}
        self.writer.add_item(colors={"color_0": img}, states=states, actions=actions)
        self.n += 1
        return None

    def close(self):
        if self.on:
            self.stop()
        for w in self.writers.values():
            try:
                w.close()
            except Exception:
                pass
        if self.cam is not None:
            self.cam.close()


def load_episode(path):
    """Arm actions (N x 14) of a recorded episode (dir with data.json, or the json itself)."""
    import json
    p = Path(path).expanduser()
    if p.is_dir():
        p = p / "data.json"
    data = json.loads(p.read_text())["data"]
    return np.array([d["actions"]["left_arm"]["qpos"] + d["actions"]["right_arm"]["qpos"] for d in data], float)


# ------------------------------------------------------------------ main
def main():
    cfg = yaml.safe_load((REPO / "configs" / "task.yaml").read_text())
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default=cfg.get("robot", {}).get("network_interface", "enp12s0"))
    ap.add_argument("--domain", type=int, default=0)
    ap.add_argument("--send-real", action="store_true", help="allow `live` (twin -> real arms/hands)")
    ap.add_argument("--max-speed", type=float, default=0.6, help="rad/s per joint for the real arms (max 2.0)")
    ap.add_argument("--tau-ff-scale", type=float, default=1.0, help="gravity feed-forward scale (0 = off)")
    ap.add_argument("--task", choices=["press", "pickplace"], default="press", help="batt in the bay / beside the table")
    ap.add_argument("--stand-back", type=float, default=0.30, metavar="M",
                    help="toe tips to the table's near edge in metres: set it to where the REAL robot stands (default 0.30)")
    ap.add_argument("--walk-speed", type=float, default=0.2, help="m/s forward/back (sideways 75%%), max 0.4")
    ap.add_argument("--turn-speed", type=float, default=0.4, help="rad/s, max 0.8")
    ap.add_argument("--gamepad", action="store_true", help="steer the twin's arms (and walking) with a game controller")
    ap.add_argument("--gamepad-device", default=None, help="default: first /dev/input/js*")
    ap.add_argument("--fake-gamepad", action="store_true", help=argparse.SUPPRESS)      # scripted pad, for tests
    ap.add_argument("--record", action="store_true", help="A / B (or `rec` / `save`) record episodes for ACT")
    ap.add_argument("--data-root", default=cfg.get("paths", {}).get("data_root_twin", "~/datasets/g1_insulation_twin"))
    ap.add_argument("--task-name", default=None, help="record a single phase with this name (default: --phases)")
    ap.add_argument("--phases", default="slide_in,seat_press",
                    help="phases recorded in turn, each its own dataset folder (default slide_in,seat_press)")
    ap.add_argument("--sim-camera", action="store_true", help="record the twin's head camera instead of the robot's (tests)")
    ap.add_argument("--img-server", default=cfg.get("robot", {}).get("img_server_ip", "192.168.123.164"))
    ap.add_argument("--show-batt", action="store_true", help="put a (collidable) batt in the twin's bay")
    ap.add_argument("--start", choices=["near", "far"], default="near",
                    help="where the robot stands at the start: near = bay's free long side (mark B), far = behind the "
                         "flat surface (mark A). Later: type `spot near` / `spot far` when the robot is on a mark")
    ap.add_argument("--flat-surface", default="0.62,0.81", metavar="W,H",
                    help="flat surface along the bay's far long side: width,height in m (default 0.62,0.81; 'none' = off)")
    ap.add_argument("--press-depth", type=float, default=0.03, help="m below the rim a palm may go over the bay (max 0.06)")
    ap.add_argument("--no-viewer", action="store_true", help="terminal only (for tests)")
    ap.add_argument("--duration", type=float, default=0.0, help="--no-viewer: quit after this many seconds")
    a = ap.parse_args()
    if not 0.0 < a.max_speed <= 2.0:
        sys.exit("--max-speed must be in (0, 2] rad/s")
    if not 0.0 <= a.press_depth <= 0.06:
        sys.exit("--press-depth must be in [0, 0.06] m")
    if not (0.0 < a.walk_speed <= 0.4 and 0.0 < a.turn_speed <= 0.8):
        sys.exit("--walk-speed must be in (0, 0.4] m/s and --turn-speed in (0, 0.8] rad/s")

    sc = dict(cfg["scene"])
    if a.task == "pickplace":
        sc.update(cfg["pickplace"])
        sc["batt_start"] = "upright"
        sc["toe_to_table_edge"] = sc.pop("stand_back")
    sc["toe_to_table_edge"] = a.stand_back
    ins.use_hand("inspire")
    kin = rc.Robot(rc.build_scene(sc).compile())
    fs = None if a.flat_surface.lower() == "none" else tuple(float(v) for v in a.flat_surface.split(","))
    twin = Twin(sc, kin, keep_batt=a.show_batt, flat_surface=fs)
    m, d = twin.m, twin.d
    geo = rc.geometry(sc)
    twin.near_edge_x = geo["table_edge_x"]
    if fs:
        twin.add_far_spot(geo["table_edge_x"] + sc["bay_length"] + 2 * sc["frame_width"] + fs[0])
    if a.start != "near":
        if a.start not in twin.spots:
            sys.exit("--start far needs the flat surface (--flat-surface)")
        twin.go_spot(a.start)

    link = RealLink(a.iface, a.domain, a.send_real)
    print(f"waiting for rt/lowstate on {a.iface} (domain {a.domain}) ...")
    t0 = time.time()
    while link.state()[0] is None:
        if time.time() - t0 > 5:
            sys.exit("no rt/lowstate within 5 s: robot on? cable? `nmcli con up g1-robot`?")
        time.sleep(0.05)
    sender = ArmSender(link, twin, a.max_speed, a.tau_ff_scale) if a.send_real else None
    if sender:
        sender.start()
    walker = Walker(link, a.walk_speed, a.turn_speed) if a.send_real else None
    if walker:
        walker.start()
    table_x = geo["table_edge_x"]

    pad, arms = None, None
    if a.gamepad or a.fake_gamepad:
        from gamepad import Gamepad, ScriptedPad
        from gamepad_arms import GamepadArms
        if a.fake_gamepad:
            pad = ScriptedPad([(1.0, {}), (2.0, {"LY": 1.0}), (0.5, {"X": True}), (2.0, {}), (2.0, {"RT": 1.0}),
                               (1.0, {"RX": 1.0}), (1.5, {"LX": 0.8}), (0.5, {"Y": True}), (2.0, {}),
                               (0.5, {"START": True}), (4.0, {})])
        else:
            try:
                pad = Gamepad(a.gamepad_device)
            except RuntimeError as e:
                sys.exit(str(e))
        print(f"controller: {pad.name} ({pad.profile_name} layout)")
        arms = GamepadArms(kin, press_depth=a.press_depth)
    rec = None
    if a.record:
        known = {
            "slide_in": {"goal": "slide the batt from the flat surface into the bay",
                         "desc": "The batt lies flat on the surface along the far long side of the bay. Standing behind "
                                 "that surface, push it with both palms so it slides part of the way over the bay, then retract.",
                         "steps": "step1: palms behind the batt; step2: push it towards the bay; step3: retract;"},
            "seat_press": {"goal": "seat the batt fully and press it flush",
                           "desc": "Standing at the other long side of the bay: palms on the batt, pull it the rest of the "
                                   "way so it drops in, then press it flush with both palms in the middle, on the left and "
                                   "on the right, then retract.",
                           "steps": "step1: pull the batt in; step2: press middle; step3: press left; "
                                    "step4: press right; step5: retract;"},
        }
        names = [a.task_name] if a.task_name else [n.strip() for n in a.phases.split(",") if n.strip()]
        phases = [dict({"name": n, "goal": n.replace("_", " "), "desc": n.replace("_", " "), "steps": ""},
                       **known.get(n, {})) for n in names]
        xr_root = Path(cfg["paths"]["xr_teleoperate"]).expanduser()
        try:
            rec = Recorder(a.data_root, phases, xr_root, a.img_server, a.sim_camera, twin)
        except RuntimeError as e:
            sys.exit(str(e))
        print(f"recording phases {[t['name'] for t in phases]} under {rec.data_root} "
              f"({'twin camera (TEST data)' if a.sim_camera else 'robot head camera'}); next: {rec.phase}")
    play = {"q": None, "i": 0, "t": 0.0}
    discard = []

    mode = {"v": "mirror"}          # mirror | edit | live
    cmds = []

    def reader():
        for line in sys.stdin:
            cmds.append(line.strip())
    threading.Thread(target=reader, daemon=True).start()
    print("-" * 70)
    print("commands:  live  stop  edit  mirror  zero  set <joint> <rad>  walk  move <vx> <vy> <wz> <s>  halt  q")
    print("           rec  save  discard  phase <name>  play <episode dir>  spot near|far  (recording / replay / marks)")
    if pad is not None:
        print("CONTROLLER (works in edit / live):  left stick = palms forward/back + sideways,  right stick = up/down +")
        print("  apart/together,  RT = press down,  LT held = slow,  X = palms down (press),  Y = palms forward (push),")
        print("  START = ready pose,  D-pad = walk,  LB/RB = turn,  A = record,  B = save,  BACK = STOP all")
    print("walking (after `walk`): click the viewer, hold Up/Down = forward/back, Left/Right = sideways,")
    print("  , / . = turn, SPACE = stop")
    print("move the twin (edit/live): Control panel sliders (right side of the viewer), or double-click a")
    print("forearm/hand and Ctrl+right-drag it. Real arms follow only in `live`" +
          ("" if a.send_real else " (disabled: start with --send-real)") + ".")
    print("-" * 70)

    def contacts_now():     # arm contacts at the REAL arm pose
        low = link.state()[0]
        keep = d.qpos.copy()
        twin.set_body(low["q"], low["quat"], include_arms=True)
        mujoco.mj_forward(m, d)
        out = twin.self_contacts()
        d.qpos[:] = keep
        mujoco.mj_forward(m, d)
        return out

    def stop_recording(keep):
        if rec is None:
            return
        ep = (rec.writer.episode_dir, rec.phase) if rec.on else None
        print(rec.stop(keep))
        if not keep and ep:
            discard.append(ep)

    def handle(c):
        raw, c = c, c.lower()
        low = link.state()[0]
        if c in ("q", "quit", "exit"):
            if walker:
                walker.halt()
            return False
        if c == "mirror":
            if sender and sender.state != "idle":
                print("real arms are live: type `stop` first")
            else:
                mode["v"] = "mirror"
                print("MIRROR: twin follows the real robot")
        elif c == "edit":
            if sender and sender.state != "idle":
                print("real arms are live: type `stop` first")
            else:
                mode["v"] = "edit"
                twin.snap_arms(low["q"][ARM_IDX])
                print("EDIT: move the twin freely; nothing is sent to the robot")
        elif c == "live":
            if not sender:
                print("not allowed: start with --send-real")
                return True
            low, age, hand, hage = link.state()
            tilt = np.degrees(np.abs(low["rpy"][:2])).max()
            if age > STALE_FREEZE:
                print(f"refused: robot state is {age:.2f} s old")
            elif tilt > 15:
                print(f"refused: robot tilted {tilt:.0f} deg")
            elif np.any(low["q"][ARM_IDX] < twin.arm_lim[:, 0] - 0.1) or np.any(low["q"][ARM_IDX] > twin.arm_lim[:, 1] + 0.1):
                print("refused: a real arm joint is outside the model's limits")
            elif contacts_now():
                print("refused: the twin's arms touch " + ", ".join(sorted(contacts_now())) + ". The virtual table "
                      "is not where the real one is: restart with the right --stand-back, or move the arms first")
            else:
                twin.snap_arms(low["q"][ARM_IDX])
                if hand is not None and hage < 0.5:
                    d.ctrl[twin.hand_act] = hand_norm_to_q(hand)
                sender.set_goal(twin.arm_q(), hand_q_to_norm(d.ctrl[twin.hand_act]))
                print(sender.start_live(low))
                mode["v"] = "live"
        elif c == "stop":
            if sender and sender.stop_live():
                print("returning arms to the start pose, then releasing ...")
            mode["v"] = "mirror"
        elif c.startswith("set "):      # set <joint name or part of it> <angle rad>: move a twin arm/hand joint
            parts = c.split()
            if mode["v"] == "mirror":
                print("in mirror mode the twin follows the robot: type `edit` or `live` first")
            elif len(parts) != 3:
                print("usage: set <joint> <rad>   e.g.  set left_elbow 0.5")
            else:
                hits = [n for n in twin.act if parts[1] in n.lower()]
                if len(hits) != 1:
                    print(f"{parts[1]!r} matches {hits or 'no actuated joint'}")
                else:
                    lo, hi = m.actuator_ctrlrange[twin.act[hits[0]]]
                    v = float(np.clip(float(parts[2]), lo, hi))
                    d.ctrl[twin.act[hits[0]]] = v
                    print(f"twin {hits[0]} -> {v:.3f} rad")
        elif c.startswith("phase"):
            parts = c.split()
            print(rec.set_phase(parts[1]) if rec and len(parts) == 2 else
                  (f"next phase: {rec.phase}" if rec else "start with --record"))
        elif c in ("rec", "save", "discard"):
            if rec is None:
                print("start with --record")
            elif c == "rec":
                if mode["v"] != "live" and not (a.sim_camera and mode["v"] == "edit"):
                    print("record in `live` (the data must come from the real robot); --sim-camera allows edit mode")
                else:
                    print(rec.start())
            else:
                stop_recording(keep=(c == "save"))
        elif c.startswith("play"):
            parts = raw.split(maxsplit=1)
            if mode["v"] == "mirror":
                print("type `edit` (twin only) or `live` (real robot follows) first")
            elif len(parts) != 2:
                print("usage: play <episode dir>")
            else:
                try:
                    play["q"], play["i"], play["t"], play["glide"] = load_episode(parts[1]), 0, time.time(), True
                    first = play["q"][0]
                    gap = np.abs(first - twin.arm_q()).max()
                    print(f"replaying {len(play['q'])} frames ({len(play['q']) / 30:.1f} s); start pose is {gap:.2f} rad "
                          "away, the arms glide there first (BACK stops)")
                except Exception as e:
                    print(f"cannot load {parts[1]}: {e}")
        elif c.startswith("spot"):
            parts = c.split()
            if len(parts) == 2 and parts[1] in twin.spots:
                twin.go_spot(parts[1])
                if arms is not None:
                    arms.sync(twin.arm_q())
                print(f"twin placed on spot {parts[1]} (robot must stand on that floor mark now)")
            else:
                print(f"usage: spot {'|'.join(twin.spots)}")
        elif c == "zero":
            twin.yaw0 = None
            print("twin yaw and position re-zeroed (back on its start spot)")
        elif c in ("walk", "move", "halt") or c.startswith("move "):
            if not walker:
                print("not allowed: start with --send-real")
            elif c == "walk":
                print(walker.enable(not walker.enabled))
            elif c == "halt":
                walker.halt()
                print("halt")
            else:
                parts = c.split()
                try:
                    vx, vy, wz, secs = (float(x) for x in parts[1:5])
                    if len(parts) != 5:
                        raise ValueError
                    print(walker.move((vx, vy, wz), secs))
                except ValueError:
                    print("usage: move <vx m/s> <vy m/s> <yaw rad/s> <seconds>   e.g.  move 0.1 0 0 2")
        elif c:
            print(f"unknown command {c!r}")
        return True

    last_print, n_tick = 0.0, 0
    viewer = None
    if not a.no_viewer:
        from mujoco import viewer as mjviewer
        viewer = mjviewer.launch_passive(m, d, key_callback=(walker.key if walker else None))
        viewer.cam.lookat[:] = [rc.geometry(sc)["bay_x0"] - 0.1, 0, 0.75]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.4, 200, -20
    frame = 1 / 60
    n_sub = max(1, int(round(frame / m.opt.timestep)))
    t_end = time.time() + a.duration if a.duration else None
    prev_mode, pad_lost, last_warn = None, False, 0.0
    try:
        while True:
            t = time.perf_counter()
            while cmds:
                if not handle(cmds.pop(0)):
                    raise KeyboardInterrupt
            if viewer is not None and not viewer.is_running():
                break
            if t_end and time.time() > t_end:
                break
            low, age, hand, hage = link.state()
            odom = link.odom()
            if sender and sender.state == "idle" and mode["v"] == "live":
                mode["v"] = "mirror"
            mirror = mode["v"] == "mirror"
            now = time.time()
            # ---------------- controller buttons (one-shot) and walking
            if pad is not None:
                if not pad.connected():
                    if not pad_lost:
                        print(">> CONTROLLER DISCONNECTED: walking halted, arms hold", flush=True)
                        pad_lost = True
                        if walker:
                            walker.halt()
                elif pad.pressed("BACK"):
                    print(">> BACK: STOP all (walking halted, recording discarded, arms frozen)", flush=True)
                    if walker:
                        walker.halt()
                    if sender:
                        sender.hold()
                    stop_recording(keep=False)
                    play["q"] = None
                    arms.sync(twin.arm_q())
                else:
                    if pad.pressed("A"):
                        handle("rec")
                    if pad.pressed("B"):
                        handle("save")
                    if not mirror:
                        if pad.pressed("X"):
                            arms.set_pose("press", now)
                        if pad.pressed("Y"):
                            arms.set_pose("push", now)
                        if pad.pressed("START"):
                            arms.go_ready(now)
                    if walker and walker.enabled:
                        dpx, dpy = pad.axis("DPX"), pad.axis("DPY")
                        turn = (1.0 if pad.held("LB") else 0.0) - (1.0 if pad.held("RB") else 0.0)
                        walker.set_pad([np.sign(dpy) if abs(dpy) > 0.5 else 0.0,
                                        -np.sign(dpx) if abs(dpx) > 0.5 else 0.0, turn])
            lk = viewer.lock() if viewer is not None else _NoLock()
            with lk:
                # ---------------- arm targets: replay, or the controller (edit / live)
                if not mirror and mode["v"] != prev_mode and arms is not None:
                    arms.sync(twin.arm_q())
                prev_mode = mode["v"]
                if not mirror and play["q"] is not None:
                    cur = d.ctrl[twin.arm_act].copy()
                    if play.get("glide", True):
                        tgt = play["q"][0]
                        d.ctrl[twin.arm_act] = cur + np.clip(tgt - cur, -0.5 * frame, 0.5 * frame)
                        if np.abs(tgt - cur).max() < 0.02:
                            play["glide"], play["t"] = False, now
                    else:
                        i = int((now - play["t"]) * 30)
                        if i >= len(play["q"]):
                            print(">> replay finished", flush=True)
                            play["q"], play["glide"] = None, True
                            if arms is not None:
                                arms.sync(twin.arm_q())
                        else:
                            d.ctrl[twin.arm_act] = play["q"][i]
                elif not mirror and arms is not None and not pad_lost:
                    if viewer is not None and viewer.perturb.active:
                        arms.sync(twin.arm_q())                 # mouse drag wins while it lasts
                    else:
                        px, py, pyaw = twin.heading()
                        dz = d.qpos[twin.base_q + 2] - kin.pelvis_z
                        table = None if abs(pyaw) > 0.35 else {
                            "edge_x": table_x - px, "bay_x0": geo["bay_x0"] - px,
                            "bay_x1": geo["bay_x0"] + sc["bay_length"] - px, "rim_z": geo["surface_z"] - dz,
                            "y": geo["shift_y"] - py, "half_w": sc["bay_width"] / 2}
                        d.ctrl[twin.arm_act] = arms.update(pad, frame, now, table)
                if mirror and hand is not None and hage < 0.5:
                    d.ctrl[twin.hand_act] = hand_norm_to_q(hand)
                for _ in range(n_sub):
                    twin.set_body(low["q"], low["quat"], include_arms=mirror, odom=odom)
                    mujoco.mj_step(m, d)
                twin.set_body(low["q"], low["quat"], include_arms=mirror, odom=odom)
                mujoco.mj_forward(m, d)
                if walker:      # no walking forward into the (virtual) table
                    px, py, pyaw = twin.heading()
                    toe = px + 0.17 * np.cos(pyaw)
                    blocked = abs(pyaw) < np.radians(60) and toe > table_x - 0.05
                    if blocked and not walker.block_fwd:
                        print(">> forward walking blocked: the twin's toes are at the (virtual) table edge", flush=True)
                    walker.block_fwd = blocked
                    while walker.events:
                        print(">>", walker.events.pop(0), flush=True)
                if not mirror and viewer is not None and viewer.perturb.active:
                    d.ctrl[twin.arm_act] = twin.arm_q()      # dragged: stay where it was dragged to
                if sender:
                    if mode["v"] == "live":
                        sender.set_goal(twin.arm_q(), hand_q_to_norm(twin.hand_q()))
                    while sender.events:
                        ev = sender.events.pop(0)
                        print(">>", ev)
                        if ev.startswith("FAULT") or ev.startswith("HOLD"):
                            twin.snap_arms(low["q"][ARM_IDX])
                            if arms is not None:
                                arms.sync(twin.arm_q())
                            stop_recording(keep=False)
                if rec is not None and rec.on:
                    real = low["q"][ARM_IDX] if mode["v"] == "live" else twin.arm_q()
                    warn = rec.tick(now, real, hand if (hand is not None and hage < 0.5) else None,
                                    twin.arm_q(), hand_q_to_norm(twin.hand_q()))
                    if warn and now - last_warn > 2:
                        print(">>", warn, flush=True)
                        last_warn = now
                    if mode["v"] != "live" and not a.sim_camera:
                        stop_recording(keep=False)
                        print(">> left live: recording discarded", flush=True)
                if discard and rec is not None and rec.writers[discard[0][1]].is_ready():
                    import shutil
                    ep = Path(discard.pop(0)[0])
                    dest = Path(a.data_root).expanduser() / "_discarded" / f"{ep.name}_{time.strftime('%H%M%S')}"
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.move(str(ep), str(dest))
                    print(f">> discarded episode moved to {dest}", flush=True)
            if viewer is not None:
                live_txt = f"{sender.state} w={sender.weight:.2f} err={sender.err:.2f}rad" if sender else "send off"
                if walker:
                    wv = walker.cmd
                    walk_txt = (("WALK on" + (" (table ahead)" if walker.block_fwd else "") +
                                 f"  vx {wv[0]:+.2f} vy {wv[1]:+.2f} wz {wv[2]:+.2f}  "
                                 "| Up/Down Left/Right , . SPACE") if walker.enabled else "walk off (type `walk`)")
                else:
                    walk_txt = "walk off (needs --send-real)"
                extra = ""
                if rec is not None:
                    extra += (f"\nREC [{rec.phase}] {time.time() - rec.t0:4.1f}s  {rec.n} frames" if rec.on
                              else f"\nnext: [{rec.phase}]  (A = record)")
                if pad is not None:
                    extra += "\ncontroller LOST" if pad_lost else f"\n{arms.note}" if arms.note else ""
                if play["q"] is not None:
                    extra += "\nREPLAY"
                try:
                    viewer.set_texts((None, int(mujoco.mjtGridPos.mjGRID_TOPLEFT),
                                      f"{mode['v'].upper()}\n " + "\n " * extra.count("\n"),
                                      f"{live_txt} | state age {age * 1000:.0f} ms\n{walk_txt}{extra}"))
                except Exception:
                    pass
                viewer.sync()
            n_tick += 1
            if time.time() - last_print > 2.0:
                last_print = time.time()
                r, p, y = np.degrees(low["rpy"])
                hot = int(np.argmax(low["temp"]))
                warn = "  << HOT" if low["temp"][hot] >= 85 else ""
                diff = np.abs(twin.arm_q() - low["q"][ARM_IDX]).max()
                live = f" | sender {sender.state} w={sender.weight:.2f} err {sender.err:.2f}" if sender else ""
                if walker and walker.enabled:
                    live += f" | walk vx {walker.cmd[0]:+.2f} vy {walker.cmd[1]:+.2f} wz {walker.cmd[2]:+.2f}"
                if arms is not None and arms.q:
                    pl = arms.palms()
                    live += " | palms L " + " ".join(f"{v:+.2f}" for v in pl["left"]) + " R " + \
                            " ".join(f"{v:+.2f}" for v in pl["right"])
                if odom is not None:
                    px, py, pyaw = twin.heading()
                    live += f" | twin at x {px:+.2f} y {py:+.2f} yaw {np.degrees(pyaw):+.0f}"
                print(f"[{mode['v']}] rpy {r:+.1f} {p:+.1f} {y:+.1f} deg | twin-real arm diff {diff:.2f} rad | "
                      f"state {age * 1000:.0f} ms | hottest {G1_JOINTS[hot]} {low['temp'][hot]:.0f}C{warn}{live}",
                      flush=True)
            time.sleep(max(0.0, frame - (time.perf_counter() - t)))
    except KeyboardInterrupt:
        pass
    finally:
        if walker:
            walker.halt()
            time.sleep(0.25)        # let the stop commands go out
            walker.enable(False)
            walker.running = False
        if sender and sender.stop_live():
            print("returning real arms to the start pose and releasing ...", flush=True)
            t = time.time()
            while sender.state != "idle" and time.time() - t < 20:
                while sender.events:
                    print(">>", sender.events.pop(0), flush=True)
                time.sleep(0.05)
            while sender.events:
                print(">>", sender.events.pop(0), flush=True)
        if sender:
            sender.running = False
        if rec is not None:
            if rec.on:
                print("quitting while recording: the episode is SAVED, check it (delete it if it is a bad one)")
            stop_recording(keep=True)
            time.sleep(0.5)
            rec.close()
        if viewer is not None:
            viewer.close()
        print("bye", flush=True)
        os._exit(0)     # skip CycloneDDS teardown at interpreter exit (it segfaults; everything is stopped by now)


class _NoLock:
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


if __name__ == "__main__":
    main()
