"""Meta Quest 3 controller scheme for teleoperating the G1: buttons and sticks -> arm, hand and walking commands.

No hand tracking, no pose following: the headset only shows the robot's camera, its pose is not used. Each arm keeps a target
hand pose (position, palm roll / pitch / yaw, elbow position) that the sticks move at a limited speed; a damped-least-squares
IK on the arm joints turns it into joint targets. Used by sim/teleop_sim.py (--input-mode controller); no viewer or DDS
dependency, so a real-robot script can reuse it. All speeds and the stick bindings are in configs/task.yaml (`controls:`).

Per controller (left controller = left arm, right = right arm), the same layout on both:
    stick                  moves the hand / elbow; WHAT it does depends on the layer (below). Small deflections move slowly
    stick CLICK            toggle that arm's stick layer:  base  <->  reach
        base layer         stick up/down = hand up/down      stick left/right = elbow out/in
        reach layer        stick up/down = hand forward/back stick left/right = hand sideways
    GRIP held (R1 / L1)    orient layer: stick up/down = palm pitch (fingers up/down), left/right = palm yaw (fingers left/right)
                           A / X = roll the palm down,  B / Y = roll it back          (0 deg = palms face each other)
    TRIGGER (R2 / L2)      close that hand (analog)
    A (right) / X (left)   WITHOUT the grip: speed up (A) / slow down (X), for both arms
Both grips held together, sticks and buttons idle for ~1 s: both hands glide back to the ready pose.
Walking:  hold B (right) + LEFT stick: up/down forward/back, left/right sideways (the left stick leaves the arm meanwhile)
          hold Y (left)  + RIGHT stick: left/right turn                          (the right stick leaves the arm meanwhile)
          With the grip held, B / Y are roll buttons, so roll never walks the robot.
"""
from dataclasses import dataclass, field

import numpy as np
import mujoco

import reach_check as rc

SIDES = rc.SIDES
FINGER_MAX = 1.5                # rad at full trigger (Inspire proximal range 0..1.7)
THUMB_BEND_MAX = 0.45           # (0..0.5)
THUMB_ROT_MAX = 1.1             # (-0.1..1.3): thumb swings across the palm
HAND_LIMITS = {"x": (0.05, 0.60), "z": (0.35, 1.45)}      # hand target box, pelvis frame, z absolute (pelvis z is ~0.78)
HAND_Y = {"left": (-0.05, 0.60), "right": (-0.60, 0.05)}
ELBOW_Y = {"left": (0.12, 0.55), "right": (-0.55, -0.12)}
ACTIONS = ("hand_up", "hand_forward", "hand_right", "elbow_out", "palm_pitch_up", "palm_yaw_right", "none")
LAYERS = ("base", "reach", "orient")
DEFAULT_LAYERS = {"base": {"y": "hand_up", "x": "elbow_out"},
                  "reach": {"y": "hand_forward", "x": "hand_right"},
                  "orient": {"y": "palm_pitch_up", "x": "palm_yaw_right"}}


@dataclass
class SideInput:
    stick: np.ndarray = field(default_factory=lambda: np.zeros(2))   # x: right +, y: up + (flipped from the Quest's front = -y)
    click: bool = False
    trigger: float = 0.0     # 0 open .. 1 closed
    grip: bool = False
    a: bool = False          # A on the right controller, X on the left
    b: bool = False          # B on the right controller, Y on the left


def _dz(v, dz):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < dz:
        return np.zeros(2)
    return v * (min(n, 1.0) - dz) / (1 - dz) / n          # rescaled so the output still reaches 1 at full deflection


def inputs_from_tele(td, deadzone=0.15):
    """TeleData from televuer's controller mode (left_ctrl_*, right_ctrl_*) -> {side: SideInput}."""
    out = {}
    for side in SIDES:
        g = lambda k: getattr(td, f"{side}_ctrl_{k}")
        s = np.asarray(g("thumbstickValue"), float)                  # front = (0, -1), right = (1, 0)
        out[side] = SideInput(stick=_dz([s[0], -s[1]], deadzone), click=bool(g("thumbstick")),
                              trigger=float(np.clip(1.0 - g("triggerValue") / 10.0, 0.0, 1.0)),   # televuer: 10 -> 0 when pulled
                              grip=bool(g("squeeze")) or float(g("squeezeValue")) > 0.5, a=bool(g("aButton")), b=bool(g("bButton")))
    return out


def _rot(roll, pitch, yaw, side):
    """Palm orientation as a rotation matrix. Base pose: fingers forward (+x), palms facing each other. Roll about the fingers
    (positive turns the palm down), then pitch about y (positive: fingers down), then yaw about z (positive: fingers to the left)."""
    sgn = 1.0 if side == "left" else -1.0
    cr, sr = np.cos(sgn * roll), np.sin(sgn * roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


@dataclass
class Command:
    q: np.ndarray                  # 14 arm joint targets (left 7, right 7)
    hand_q: dict                   # side -> 6 Inspire joint targets (rad): pinky, ring, middle, index, thumb bend, thumb rotation
    walk: tuple                    # (forward m/s, left m/s, turn rad/s) in the robot frame
    status: str                    # short description of what the inputs are doing now (for the terminal)
    pos_err: dict                  # side -> hand position error of the IK (m)
    hud: dict = field(default_factory=dict)   # what the headset overlay shows


class ControllerScheme:
    def __init__(self, kin, cfg):
        self.kin, self.cfg = kin, cfg
        self.m, self.d = kin.m, kin.d
        self.eb = {s: self.m.body(f"{s}_elbow_link").id for s in SIDES}
        sp = cfg.get("speeds", {})
        self.speeds = {"hand": sp.get("hand", cfg.get("hand_speed", 0.20)), "elbow": sp.get("elbow", cfg.get("elbow_speed", 0.15)),
                       "rotate": sp.get("rotate", cfg.get("roll_speed", 1.5)), "walk": sp.get("walk", cfg.get("walk_speed", 0.25)),
                       "turn": sp.get("turn", cfg.get("turn_speed", 0.6))}
        self.steps = list(cfg.get("speed_steps", [0.25, 0.5, 1.0, 1.5, 2.0]))
        self.speed_i = int(cfg.get("speed_default_index", 2))
        self.expo = float(cfg.get("expo", 0.5))
        self.hold_ready = float(cfg.get("hold_ready_s", 1.0))
        inv = cfg.get("invert", {})
        self.inv_y, self.inv_x = (-1.0 if inv.get("up_down") else 1.0), (-1.0 if inv.get("left_right") else 1.0)
        lim = cfg.get("limits", {})
        self.lim_roll = lim.get("roll", cfg.get("roll_range", [-0.5, 2.0]))
        self.lim_pitch = lim.get("pitch", [-0.9, 1.2])
        self.lim_yaw = lim.get("yaw", [-0.8, 0.8])
        self.layers = {k: dict(DEFAULT_LAYERS[k], **cfg.get("layers", {}).get(k, {})) for k in LAYERS}
        for k, v in self.layers.items():
            for ax, act in v.items():
                if act not in ACTIONS:
                    raise ValueError(f"controls.layers.{k}.{ax}: '{act}' is not one of {ACTIONS}")
        self.arm = {}
        self.prev = {s: SideInput() for s in SIDES}
        self.reset({s: kin.home[kin.q_adr[s]] for s in SIDES})

    # ---- kinematics on the sim's arm model
    def _pose(self, side, q):
        m, d, kin = self.m, self.d, self.kin
        d.qpos[:] = kin.home
        d.qpos[kin.q_adr[side]] = q
        mujoco.mj_kinematics(m, d)
        b = d.body(kin.wrist[side])
        R = b.xmat.reshape(3, 3)
        return b.xpos + R @ rc.EE_OFFSET, R @ rc.PALM_NORMAL[side], R[:, 0], d.xpos[self.eb[side]].copy()

    def _ik(self, side, p_t, orient, elbow_y_t, iters=8, q0=None, elbow_zmin=None):
        """orient = (roll, pitch, yaw)."""
        m, d, kin = self.m, self.d, self.kin
        qa, va, lim = kin.q_adr[side], kin.v_adr[side], kin.lim[side]
        R_t = _rot(*orient, side)
        n0 = np.array([0.0, -1.0, 0.0]) if side == "left" else np.array([0.0, 1.0, 0.0])
        n_t, f_t = R_t @ n0, R_t @ np.array([1.0, 0.0, 0.0])
        q = (self.arm[side]["q"] if q0 is None else q0).copy()
        jp, jr, je = np.zeros((3, m.nv)), np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            p, n, f, e = self._pose(side, q)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jac(m, d, jp, jr, p, kin.wrist[side])
            rows, errs = [jp[:, va], 0.3 * jr[:, va]], [p_t - p, 0.3 * (np.cross(n, n_t) + np.cross(f, f_t))]
            mujoco.mj_jac(m, d, je, None, e, self.eb[side])
            if elbow_zmin is not None and e[2] < elbow_zmin + 0.005:         # elbow too low: the forearm would hit the table edge
                rows.append(je[2:3, va]); errs.append(np.array([elbow_zmin + 0.01 - e[2]]))
            J, err = np.vstack(rows), np.concatenate(errs)
            Jp = J.T @ np.linalg.inv(J @ J.T + 1e-3 * np.eye(len(err)))
            dq = Jp @ err                                                    # secondary task below: elbow sideways position
            Je = je[1:2, va]
            N = np.eye(len(qa)) - Jp @ J
            v = (N @ Je.T)[:, 0]
            if v @ v > 1e-9:
                dq += v * (elbow_y_t - e[1]) / (v @ v + 1e-3) * 0.5
            q = np.clip(q + np.clip(dq, -0.2, 0.2), lim[:, 0], lim[:, 1])
        p, *_ = self._pose(side, q)
        return q, float(np.linalg.norm(p_t - p))

    def reset(self, q_arms):
        """(Re)start in the ready pose: hands in front of the chest, fingers forward, palms facing each other. The IK cannot start
        from the arms hanging down (fingers forward at the hip is out of reach), so the pose is solved from several seeds; the
        start is two-stage (raise close to the body, then glide forward), because a straight swing from hanging to the front
        would sweep the forearms through the table's face."""
        self.arm = {}
        self.stage_t = 0.0
        self.ready, self.q_ready = {}, {}
        rng = np.random.default_rng(0)
        ready = self.cfg.get("ready_hand", [0.28, 0.20, 0.95])
        raised = self.cfg.get("raised_hand", [0.08, 0.22, 1.00])
        for s in SIDES:
            lim = self.kin.lim[s]
            sign = 1.0 if s == "left" else -1.0
            self.ready[s] = (np.array([ready[0], sign * ready[1], ready[2]]), sign * 0.24)
            p_t = np.array([raised[0], sign * raised[1], raised[2]])
            seeds = [np.array(q_arms[s], float), self.kin.home[self.kin.q_adr[s]].copy()] + \
                    [rng.uniform(lim[:, 0], lim[:, 1]) * 0.6 for _ in range(10)]
            best = (np.inf, None)
            for q0 in seeds:
                q, err = self._ik(s, p_t, (0.0, 0.0, 0.0), sign * 0.30, iters=200, q0=q0)
                if err < best[0]:
                    best = (err, q)
                if err < 0.005:
                    break
            p, n, f, e = self._pose(s, best[1])
            self.arm[s] = {"p": p.copy(), "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "elbow_y": float(e[1]), "q": best[1],
                           "reach": False}
            bestr = (np.inf, best[1])                                  # fallback seed for gliding back to the ready pose
            for q0 in [best[1]] + seeds[1:]:
                qr, errr = self._ik(s, self.ready[s][0], (0.0, 0.0, 0.0), self.ready[s][1], iters=200, q0=q0)
                if errr < bestr[0]:
                    bestr = (errr, qr)
                if errr < 0.005:
                    break
            self.q_ready[s] = bestr[1]
        self._hold_t = 0.0

    def go_ready(self):
        """Glide both hands back to the ready pose (stage 2 of the start), orientation reset."""
        self.stage_t = 1.0
        for s in SIDES:
            self.arm[s].update(roll=0.0, pitch=0.0, yaw=0.0, reach=False)

    def _stick(self, v):
        """Expo curve: small deflections move slowly, full deflection still reaches full speed."""
        v = np.asarray(v, float) * np.array([self.inv_x, self.inv_y])
        return self.expo * v ** 3 + (1 - self.expo) * v

    def _cmd(self, inp, status, pos_err=None, walk=(0.0, 0.0, 0.0), walking=False, turning=False):
        return Command(q=np.concatenate([self.arm["left"]["q"], self.arm["right"]["q"]]),
                       hand_q={s: self.hand_q(inp[s].trigger) for s in SIDES}, walk=walk, status=status,
                       pos_err=pos_err or {s: 0.0 for s in SIDES}, hud=self._hud(status if "..." in status or "ready" in status else "",
                                                                               walking, turning, inp))

    # ---- one control tick
    def update(self, inp, dt, table=None):
        """table: None, or {"edge_x": near edge of the table in the pelvis frame (m), "rim_z": height of its rim}. With it, a hand
        cannot be pushed through the table's face and the elbows stay above the rim while the hand is over the table."""
        if self.stage_t < 1.0:                            # stage 1: hold the raised pose
            self.stage_t += dt
            self.prev = {s: inp[s] for s in SIDES}
            return self._cmd(inp, "raising the hands ...")
        if self.stage_t < 9.0:                            # stage 2: glide to the ready pose, over the rim (sticks ignored)
            moving = False
            err = {}
            for s in SIDES:
                a = self.arm[s]
                goal, eb = self.ready[s]
                dv = goal - a["p"]
                dist = float(np.linalg.norm(dv))
                if dist > 1e-3:
                    moving = True
                    a["p"] = a["p"] + dv * min(1.0, 0.30 * dt / dist)
                a["elbow_y"] += float(np.clip(eb - a["elbow_y"], -0.3 * dt, 0.3 * dt))
                zmin = (table["rim_z"] + 0.04) if table is not None and a["p"][0] > table["edge_x"] - 0.12 else None
                q, e_ = self._ik(s, a["p"], (a["roll"], a["pitch"], a["yaw"]), a["elbow_y"], elbow_zmin=zmin)
                if e_ > 0.012:      # stuck short in a twisted wrist posture: try again from the ready-pose joints
                    q2, e2 = self._ik(s, a["p"], (a["roll"], a["pitch"], a["yaw"]), a["elbow_y"], iters=40, q0=self.q_ready[s],
                                      elbow_zmin=zmin)
                    if e2 < e_:
                        q, e_ = q2, e2
                a["q"], err[s] = q, e_
            self.prev = {s: inp[s] for s in SIDES}
            if moving:
                return self._cmd(inp, "moving to the ready pose ...", err)
            self.stage_t = 99.0
        L, R = inp["left"], inp["right"]
        # --- one-shot buttons (rising edges)
        for s in SIDES:
            if inp[s].click and not self.prev[s].click:
                self.arm[s]["reach"] = not self.arm[s]["reach"]
        if R.a and not self.prev["right"].a and not R.grip and self.speed_i < len(self.steps) - 1:
            self.speed_i += 1
        if L.a and not self.prev["left"].a and not L.grip and self.speed_i > 0:
            self.speed_i -= 1
        sp = self.steps[self.speed_i]
        # --- both grips held, everything else idle: back to the ready pose
        idle = lambda i: not i.stick.any() and not i.a and not i.b and not i.click
        if L.grip and R.grip and idle(L) and idle(R):
            self._hold_t += dt
            if self._hold_t >= self.hold_ready:
                self._hold_t = 0.0
                self.prev = {s: inp[s] for s in SIDES}
                self.go_ready()
                return self._cmd(inp, "back to the ready pose")
        else:
            self._hold_t = 0.0
        walking = R.b and not R.grip                  # hold B: the LEFT stick walks
        turning = L.b and not L.grip                  # hold Y: the RIGHT stick turns
        vx = vy = wz = 0.0
        if walking:
            s_ = self._stick(L.stick)
            vx, vy = s_[1] * self.speeds["walk"] * sp, -s_[0] * self.speeds["walk"] * sp   # stick right = robot's right = -y
        if turning:
            s_ = self._stick(R.stick)
            wz = -s_[0] * self.speeds["turn"] * sp                                         # stick right = turn right = negative yaw
        notes, pos_err = [], {}
        hs, es, rs = self.speeds["hand"] * sp, self.speeds["elbow"] * sp, self.speeds["rotate"] * sp
        for side, i, free in (("left", L, not walking), ("right", R, not turning)):
            a = self.arm[side]
            x_before = float(a["p"][0])
            layer = "orient" if i.grip else ("reach" if a["reach"] else "base")
            ux, uy = self._stick(i.stick) if free else (0.0, 0.0)
            for ax, v in (("y", uy), ("x", ux)):
                act = self.layers[layer][ax]
                if act == "hand_up":
                    a["p"][2] += v * hs * dt
                elif act == "hand_forward":
                    a["p"][0] += v * hs * dt
                elif act == "hand_right":
                    a["p"][1] += -v * hs * dt
                elif act == "elbow_out":
                    a["elbow_y"] += -v * es * dt
                elif act == "palm_pitch_up":
                    a["pitch"] -= v * rs * 0.6 * dt              # stick up = fingers tilt up
                elif act == "palm_yaw_right":
                    a["yaw"] -= v * rs * 0.6 * dt                # stick right = fingers turn right
            if i.grip and i.a:
                a["roll"] += rs * dt
            if i.grip and i.b:
                a["roll"] -= rs * dt
            a["roll"] = float(np.clip(a["roll"], *self.lim_roll))
            a["pitch"] = float(np.clip(a["pitch"], *self.lim_pitch))
            a["yaw"] = float(np.clip(a["yaw"], *self.lim_yaw))
            a["p"][0] = np.clip(a["p"][0], *HAND_LIMITS["x"])
            a["p"][1] = np.clip(a["p"][1], *HAND_Y[side])
            a["p"][2] = np.clip(a["p"][2], *HAND_LIMITS["z"])
            a["elbow_y"] = float(np.clip(a["elbow_y"], *ELBOW_Y[side]))
            zmin = None
            if table is not None:
                xe, zt = table["edge_x"] - 0.03, table["rim_z"] + 0.055
                if a["p"][2] < zt:
                    if x_before <= xe:
                        a["p"][0] = min(a["p"][0], xe)                       # outside the table, below the rim: stops at its face
                    else:
                        a["p"][2] = zt                                       # over the table: cannot go lower than the rim
                if a["p"][0] > table["edge_x"] - 0.12:                       # hand at / over the table: elbow above the rim
                    zmin = table["rim_z"] + 0.04
            q, err = self._ik(side, a["p"], (a["roll"], a["pitch"], a["yaw"]), a["elbow_y"], elbow_zmin=zmin)
            if err > 0.04:        # unreachable: pull the target back so it does not wind up beyond the arm's reach
                p_now, *_ = self._pose(side, a["q"])
                a["p"] = p_now + (a["p"] - p_now) * 0.5
            else:
                a["q"] = q
            pos_err[side] = err
            if i.stick.any() or i.grip:
                notes.append(f"{side[0].upper()}[{layer}]: hand {a['p'][0]:.2f},{a['p'][1]:+.2f},{a['p'][2]:.2f} "
                             f"rpy {np.degrees(a['roll']):.0f},{np.degrees(a['pitch']):.0f},{np.degrees(a['yaw']):.0f}° "
                             f"elbow {a['elbow_y']:+.2f}")
        if walking or turning:
            notes.append(f"walking fwd {vx:+.2f} left {vy:+.2f} m/s" if walking else f"turning {wz:+.2f} rad/s")
        self.prev = {s: inp[s] for s in SIDES}
        return self._cmd(inp, " | ".join(notes), pos_err, (vx, vy, wz), walking, turning)

    def _hud(self, msg, walking=False, turning=False, inp=None):
        h = {"speed": self.steps[self.speed_i], "msg": msg, "walking": walking, "turning": turning, "arms": {}}
        for s in SIDES:
            a = self.arm[s]
            grip = bool(inp[s].grip) if inp else False
            h["arms"][s] = {"layer": "orient" if grip else ("reach" if a["reach"] else "base"),
                            "p": a["p"].copy(), "rpy": (a["roll"], a["pitch"], a["yaw"]), "elbow": a["elbow_y"],
                            "close": float(inp[s].trigger) if inp else 0.0}
        return h

    @staticmethod
    def hand_q(closure):
        k = float(np.clip(closure, 0.0, 1.0))
        return np.array([k * FINGER_MAX] * 4 + [k * THUMB_BEND_MAX, k * THUMB_ROT_MAX])


def draw_hud(img, hud, recording=False, ok=True):
    """Overlay for the headset (not for the recorded images): what each stick does now, speed, recording, walking."""
    import cv2
    out = img.copy()
    h, w = out.shape[:2]
    out[h - 78:h] = (out[h - 78:h] * 0.35).astype(out.dtype)                        # dim strip for the text
    names = {"base": "UP/DOWN + ELBOW", "reach": "FWD/BACK + SIDE", "orient": "PITCH+YAW  A/B=roll"}
    font = cv2.FONT_HERSHEY_SIMPLEX
    for k, s in enumerate(("left", "right")):
        ar = hud["arms"][s]
        x = 8 + k * (w // 2)
        cv2.putText(out, f"{s[0].upper()}: {names[ar['layer']]}", (x, h - 56), font, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
        r, p, y = (np.degrees(v) for v in ar["rpy"])
        cv2.putText(out, f"hand {ar['p'][0]:.2f} {ar['p'][1]:+.2f} {ar['p'][2]:.2f}", (x, h - 38), font, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(out, f"roll {r:.0f} pitch {p:.0f} yaw {y:.0f}  grip {ar['close']:.0%}", (x, h - 20), font, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    top = f"speed x{hud['speed']:g}" + ("   WALK" if hud["walking"] else "") + ("   TURN" if hud["turning"] else "")
    cv2.putText(out, top, (8, 18), font, 0.55, (0, 255, 0), 1, cv2.LINE_AA)
    if hud["msg"]:
        cv2.putText(out, hud["msg"], (w // 2 - 120, 40), font, 0.55, (0, 200, 255), 1, cv2.LINE_AA)
    if recording:
        cv2.circle(out, (w - 22, 18), 8, (0, 0, 255), -1)
        cv2.putText(out, "REC", (w - 62, 23), font, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
    if not ok:
        cv2.putText(out, "HEADSET LINK LOST - reload the page", (w // 2 - 170, h // 2), font, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
    return out
