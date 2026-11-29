"""Quest index-trigger input for the serial Inspire DFX/DFQ service."""
import time

import numpy as np

from teleop.robot_control.robot_hand_inspire import (
    Inspire_Controller_DFX, MotorCmds_, unitree_go_msg_dds__MotorCmd_,
)


# Set to False if the hands turn out to be correct after all.
SWAP_HANDS = True


def trigger_target(trigger, thumb_rotation):
    """TeleVuer uses 10=released and 0=pressed; Inspire uses 1=open."""
    if not np.isfinite(trigger) or not np.isfinite(thumb_rotation):
        raise ValueError("Non-finite Inspire controller input")
    target = np.full(6, np.clip(trigger / 10.0, 0.0, 1.0))
    # Thumb opposition needs hardware-specific calibration; preserve its start pose.
    target[5] = np.clip(thumb_rotation, 0.0, 1.0)
    return target


def limited_target(current, desired, dt, rate=0.5):
    """Limit travel to half the normalized finger range per second."""
    step = rate * max(0.0, min(dt, 0.02))
    return current + np.clip(desired - current, -step, step)


class Inspire_Controller_DFX_Controller(Inspire_Controller_DFX):
    """Reuse DDS wiring, with trigger scalars replacing hand landmarks."""

    def __init__(self, *args, controller_freshness_in, **kwargs):
        self.controller_freshness_in = controller_freshness_in
        super().__init__(*args, use_retargeting=False, **kwargs)

    def control_process(self, left_trigger, right_trigger, left_state, right_state,
                        data_lock=None, states=None, actions=None, ready_in=None):
        # The parent has already received a measured state before starting us.
        with left_state.get_lock(), right_state.get_lock():
            targets = np.clip(np.array(left_state[:] + right_state[:]), 0.0, 1.0)
        thumb_rotations = targets[[5, 11]].copy()
        self.hand_msg = MotorCmds_()
        self.hand_msg.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(12)]
        last = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                dt, last = now - last, now
                with left_state.get_lock(), right_state.get_lock():
                    measured = np.array(left_state[:] + right_state[:])
                with ready_in.get_lock():
                    ready = bool(ready_in.value)
                with self.controller_freshness_in.get_lock():
                    ready = ready and now - self.controller_freshness_in.value < 0.5
                if ready:
                    with left_trigger.get_lock(), right_trigger.get_lock():
                        trigger_values = (left_trigger.value, right_trigger.value)
                    if SWAP_HANDS:
                        # Observed on the robot: right trigger moved the left hand and vice versa.
                        trigger_values = (trigger_values[1], trigger_values[0])
                    desired = np.concatenate([
                        trigger_target(trigger_values[i], thumb_rotations[i]) for i in range(2)
                    ])
                    targets = limited_target(targets, desired, dt)
                    self.ctrl_dual_hand(targets[:6], targets[6:])
                # No publishing before start or during lost controller tracking.
                if states is not None and actions is not None:
                    with data_lock:
                        states[:] = measured
                        actions[:] = targets
                time.sleep(max(0.0, 1 / self.fps - (time.monotonic() - now)))
        except KeyboardInterrupt:
            pass
