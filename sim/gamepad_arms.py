"""One game controller -> both G1 arms (and walking), for the digital twin.

Both palms move TOGETHER (the insulation job is two-handed: push the batt over, press it flat). Each frame the
sticks move a target point for each palm; inverse kinematics (IK) turns the two palm targets into the 14 arm
joint angles; the twin's arms follow those angles (and in `live` the real arms follow the twin).

  Left stick      up/down = palms forward/back        left/right = palms sideways (both together)
  Right stick     up/down = palms up/down             left/right = palms further apart / closer together
  RT (trigger)    press down (palms go down, harder pull = faster)
  LT held         slow, precise mode (30 % speed)
  X               palms DOWN  (press pose)            Y = palms FORWARD (push pose)   (smooth 1 s turn)
  START           both palms back to the ready pose (in front of the chest)
  D-pad           walk: up/down = forward/back, left/right = sideways      LB / RB = turn left / right
  A / B           start recording / stop + save        BACK = STOP everything (halt walking, freeze arms)

Table rules (the scene's table, relative to where the twin stands): a palm cannot go through the front face of
the table below the rim, cannot go lower than 5 cm above the timber rim, and over the bay it can go down to
`press_depth` below the rim (pressing into the wool). Elbows stay above the rim while a palm is over the table.
"""
import numpy as np
import mujoco

import reach_check as rc
from controller_control import _rot

SIDES = rc.SIDES
HAND_SPEED = 0.15          # m/s at full stick
SPREAD_SPEED = 0.15        # m/s, change of the distance between the palms
PRECISE = 0.3              # speed factor while LT is held
TURN_S = 1.0               # s for a palm pose change (X / Y)
READY = (0.25, 0.20, 0.95)  # forward, sideways (each hand), height of the ready pose (pelvis frame, z absolute)
BOX_X, BOX_Z = (0.05, 0.62), (0.40, 1.40)
BOX_Y = {"left": (-0.05, 0.60), "right": (-0.60, 0.05)}
POSES = {"press": (1.57, 0.0, 0.0),        # roll, pitch, yaw: palms down, fingers forward
         "push": (1.57, -1.3, 0.0),        # palms forward, fingers up (as far as the wrist allows)
         "ready": (0.0, 0.0, 0.0)}         # palms facing each other


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def _slerp(q0, q1, t):
    if np.dot(q0, q1) < 0:
        q1 = -q1
    d = float(np.clip(np.dot(q0, q1), -1, 1))
    if d > 0.9995:
        q = q0 + t * (q1 - q0)
    else:
        th = np.arccos(d)
        q = (np.sin((1 - t) * th) * q0 + np.sin(t * th) * q1) / np.sin(th)
    return q / np.linalg.norm(q)


def _mat(q):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q)
    return R.reshape(3, 3)


class GamepadArms:
    """kin = reach_check.Robot (kinematic arm model, pelvis frame). Holds the two palm targets and solves IK."""

    def __init__(self, kin, press_depth=0.03):
        self.kin, self.m, self.d = kin, kin.m, kin.d
        self.eb = {s: self.m.body(f"{s}_elbow_link").id for s in SIDES}
        self.press_depth = press_depth
        self.q = {}
        self.p = {}
        self.R = {}
        self.elbow_y = {}
        self.turn = None            # (from quats, to quats, t0) while a palm pose change is running
        self.note = ""

    # -- kinematics
    def _pose(self, side, q):
        m, d, kin = self.m, self.d, self.kin
        d.qpos[:] = kin.home
        d.qpos[kin.q_adr[side]] = q
        mujoco.mj_kinematics(m, d)
        b = d.body(kin.wrist[side])
        R = b.xmat.reshape(3, 3).copy()
        return b.xpos + R @ rc.EE_OFFSET, R, d.xpos[self.eb[side]].copy()

    def _ik(self, side, p_t, R_t, elbow_y_t, q0, iters=10, elbow_zmin=None):
        m, d, kin = self.m, self.d, self.kin
        va, lim = kin.v_adr[side], kin.lim[side]
        q = q0.copy()
        jp, jr, je = np.zeros((3, m.nv)), np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            p, R, e = self._pose(side, q)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jac(m, d, jp, jr, p, kin.wrist[side])
            rot_err = 0.5 * sum(np.cross(R[:, k], R_t[:, k]) for k in range(3))
            rows, errs = [jp[:, va], 0.3 * jr[:, va]], [p_t - p, 0.3 * rot_err]
            mujoco.mj_jac(m, d, je, None, e, self.eb[side])
            if elbow_zmin is not None and e[2] < elbow_zmin + 0.005:
                rows.append(je[2:3, va]); errs.append(np.array([elbow_zmin + 0.01 - e[2]]))
            J, err = np.vstack(rows), np.concatenate(errs)
            Jp = J.T @ np.linalg.inv(J @ J.T + 1e-3 * np.eye(len(err)))
            dq = Jp @ err
            N = np.eye(len(va)) - Jp @ J
            v = (N @ je[1:2, va].T)[:, 0]
            if v @ v > 1e-9:
                dq += v * (elbow_y_t - e[1]) / (v @ v + 1e-3) * 0.5
            q = np.clip(q + np.clip(dq, -0.15, 0.15), lim[:, 0], lim[:, 1])
        p, *_ = self._pose(side, q)
        return q, float(np.linalg.norm(p_t - p))

    # -- state
    def sync(self, q14):
        """Take over from the current arm angles (e.g. the real robot's): targets = where the palms are now."""
        for i, s in enumerate(SIDES):
            q = np.asarray(q14[7 * i:7 * i + 7], float)
            p, R, e = self._pose(s, q)
            self.q[s], self.p[s], self.R[s], self.elbow_y[s] = q, p, R, float(e[1])
        self.turn = None

    def set_pose(self, name, now):
        """Smoothly turn both palms to a named pose (press / push / ready)."""
        target = {s: _quat(_rot(*POSES[name], s)) for s in SIDES}
        self.turn = ({s: _quat(self.R[s]) for s in SIDES}, target, now)
        self.note = f"palms -> {name}"

    def go_ready(self, now):
        for s in SIDES:
            sign = 1.0 if s == "left" else -1.0
            self.p[s] = np.array([READY[0], sign * READY[1], READY[2]])
            self.elbow_y[s] = sign * 0.25
        self.set_pose("ready", now)
        self.note = "ready pose"

    # -- one control step
    def update(self, gp, dt, now, table=None):
        """gp = Gamepad (or anything with stick/axis/held). table = {"edge_x", "bay_x0", "bay_x1", "rim_z"} in the
        pelvis frame, or None. Returns the 14 arm joint targets (left 7, right 7)."""
        if not self.q:
            raise RuntimeError("call sync() first")
        k = PRECISE if gp.axis("LT") > 0.5 else 1.0
        fwd, side_, up = gp.stick("LY"), -gp.stick("LX"), gp.stick("RY")
        spread = gp.stick("RX")
        press = gp.axis("RT")
        up -= press if press > 0.1 else 0.0
        v = np.array([fwd, side_, np.clip(up, -1, 1)]) * HAND_SPEED * k * dt
        ds = spread * SPREAD_SPEED * k * dt / 2
        if self.turn is not None:
            q0, q1, t0 = self.turn
            t = min(1.0, (now - t0) / TURN_S)
            for s in SIDES:
                self.R[s] = _mat(_slerp(q0[s], q1[s], t))
            if t >= 1.0:
                self.turn = None
        out = []
        for s in SIDES:
            sign = 1.0 if s == "left" else -1.0
            p_before = self.p[s].copy()
            p = self.p[s] + v + np.array([0.0, sign * ds, 0.0])
            p[0] = np.clip(p[0], *BOX_X)
            p[1] = np.clip(p[1], *BOX_Y[s])
            p[2] = np.clip(p[2], *BOX_Z)
            zmin = None
            if table is not None:
                edge, x0, x1, rim = table["edge_x"], table["bay_x0"], table["bay_x1"], table["rim_z"]
                if p[2] < rim + 0.05 and p_before[0] <= edge - 0.03:
                    p[0] = min(p[0], edge - 0.03)                   # below the rim, in front: stops at the table face
                if p[0] > edge - 0.03:
                    over_bay = x0 + 0.03 < p[0] < x1 - 0.03 and abs(p[1] - table.get("y", 0.0)) < table.get("half_w", 0.6) - 0.03
                    p[2] = max(p[2], rim - self.press_depth if over_bay else rim + 0.05)
                if p[0] > edge - 0.12:
                    zmin = rim + 0.04                               # elbows above the rim over the table
            q, err = self._ik(s, p, self.R[s], self.elbow_y[s], self.q[s], elbow_zmin=zmin)
            if err > 0.04:          # out of reach: keep the last good target (do not wind up)
                p_now, *_ = self._pose(s, self.q[s])
                self.p[s] = p_now
            else:
                self.p[s], self.q[s] = p, q
            out.append(self.q[s])
        return np.concatenate(out)

    def palms(self):
        return {s: self.p[s].copy() for s in SIDES}
