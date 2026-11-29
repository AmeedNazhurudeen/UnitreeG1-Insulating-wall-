"""Synthetic controller frames and captured commands; no DDS initialization."""
import asyncio
from contextlib import nullcontext
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from msgpack import ExtType
from televuer.televuer import TeleVuer
from teleop.robot_control.inspire_controller_input import (
    Inspire_Controller_DFX_Controller, limited_target, trigger_target,
)


class Cell:
    def __init__(self, value):
        self.value = value

    def get_lock(self):
        return nullcontext()


class Buffer(list):
    def get_lock(self):
        return nullcontext()


class ControllerFrameTests(unittest.TestCase):
    def setUp(self):
        self.tv = TeleVuer.__new__(TeleVuer)
        self.tv.use_hand_tracking = False
        self.tv.motion_data_ready_shared = Cell(False)
        self.tv.controller_event_time_shared = Cell(0.0)
        for side in ("left", "right"):
            setattr(self.tv, side + "_arm_pose_shared", Buffer([0.0] * 16))
            for name in ("trigger", "triggerValue", "squeeze", "squeezeValue", "thumbstick", "aButton", "bButton"):
                setattr(self.tv, f"{side}_ctrl_{name}_shared", Cell(0))
            setattr(self.tv, side + "_ctrl_thumbstickValue_shared", Buffer([0.0, 0.0]))
        matrix = np.eye(4)
        matrix[:3, 3] = [0.1, 0.2, 0.3]
        self.payload = {side: matrix.flatten(order="F").tolist() for side in ("left", "right")}
        self.payload.update({"leftState": {"triggerValue": 1.0}, "rightState": {"triggerValue": 0.0}})

    def deliver(self):
        asyncio.run(self.tv.on_controller_move(SimpleNamespace(value=self.payload), None))

    def test_complete_frame_and_disconnect_timeout(self):
        with patch("televuer.televuer.time.monotonic", return_value=100.0):
            self.deliver()
            self.assertTrue(self.tv.motion_data_ready)
        self.assertEqual(self.tv.left_ctrl_triggerValue_shared.value, 1.0)
        self.assertEqual(self.tv.left_arm_pose_shared[12:15], [0.1, 0.2, 0.3])
        with patch("televuer.televuer.time.monotonic", return_value=100.6):
            self.assertFalse(self.tv.motion_data_ready)

    def test_incomplete_frames_do_not_partially_update_poses(self):
        for bad in (ExtType(0, b"\0"), [], [float('nan')] * 16):
            self.payload['right'] = bad
            self.deliver()
            self.assertFalse(self.tv.motion_data_ready)
            self.assertEqual(self.tv.left_arm_pose_shared, [0.0] * 16)

    def test_malformed_buttons_are_rejected_before_pose_updates(self):
        self.payload['rightState'] = {'triggerValue': float('nan')}
        self.deliver()
        self.assertFalse(self.tv.motion_data_ready)
        self.assertEqual(self.tv.left_arm_pose_shared, [0.0] * 16)


class InspireTriggerTests(unittest.TestCase):
    def test_trigger_direction_and_preserved_thumb_rotation(self):
        np.testing.assert_allclose(trigger_target(10, 0.25), [1, 1, 1, 1, 1, .25])
        np.testing.assert_allclose(trigger_target(0, .8), [0, 0, 0, 0, 0, .8])
        np.testing.assert_allclose(trigger_target(5, .4), [.5, .5, .5, .5, .5, .4])
        self.assertEqual(trigger_target(-100, .5)[0], 0)
        self.assertEqual(trigger_target(100, .5)[0], 1)
        with self.assertRaises(ValueError):
            trigger_target(float('nan'), .5)

    def test_rate_limit_does_not_jump_after_a_pause(self):
        np.testing.assert_allclose(limited_target(np.ones(6), np.zeros(6), 5), np.full(6, .99))

    def run_one_cycle(self, ready, freshness, swap=False):
        controller = Inspire_Controller_DFX_Controller.__new__(Inspire_Controller_DFX_Controller)
        controller.fps = 100
        controller.controller_freshness_in = Cell(freshness)
        commands = []
        controller.ctrl_dual_hand = lambda left, right: commands.append(np.r_[left, right])
        left = Buffer([.6] * 5 + [.25])
        right = Buffer([.6] * 5 + [.8])
        states, actions = Buffer([0.0] * 12), Buffer([0.0] * 12)
        with patch('teleop.robot_control.inspire_controller_input.SWAP_HANDS', swap), \
             patch('teleop.robot_control.inspire_controller_input.time.monotonic', side_effect=[100, 100.01, 100.011]), \
             patch('teleop.robot_control.inspire_controller_input.time.sleep', side_effect=KeyboardInterrupt):
            controller.control_process(Cell(0), Cell(10), left, right, nullcontext(), states, actions, Cell(ready))
        return commands, states, actions

    def test_no_commands_before_start_or_after_tracking_expires(self):
        for ready, freshness in ((False, 100), (True, 99)):
            commands, _, _ = self.run_one_cycle(ready, freshness)
            self.assertEqual(commands, [])

    def test_commands_are_independent_and_recorded_in_left_right_order(self):
        commands, states, actions = self.run_one_cycle(True, 100)
        self.assertEqual(len(commands), 1)
        self.assertLess(commands[0][0], .6)
        self.assertGreater(commands[0][6], .6)
        self.assertEqual(commands[0][5], .25)
        self.assertEqual(commands[0][11], .8)
        np.testing.assert_allclose(commands[0], actions)
        self.assertEqual(states[0], .6)

    def test_swap_hands_exchanges_left_and_right_triggers(self):
        commands, _, _ = self.run_one_cycle(True, 100, swap=True)
        self.assertGreater(commands[0][0], .6)   # left hand now follows the right trigger (released)
        self.assertLess(commands[0][6], .6)      # right hand follows the left trigger (pressed)


if __name__ == '__main__':
    unittest.main()
