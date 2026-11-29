"""Synthetic inputs/fake RPCs only; no robot initialization."""
import math
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from teleop.robot_control.quest_locomotion import (
    QuestWalkingGate, QuestLocomotion, ensure_regular_mode, ZERO, MAX_SPEED, MAX_BACK, MAX_SIDE, MAX_YAW,
)


def data(left=(0, 0), right=(0, 0), grips=(0, 0)):
    return SimpleNamespace(left_ctrl_thumbstickValue=left, right_ctrl_thumbstickValue=right,
                           left_ctrl_squeezeValue=grips[0], right_ctrl_squeezeValue=grips[1])


class WalkingTests(unittest.TestCase):
    def arm(self, gate):
        gate.command(data(), True)
        gate.command(data(grips=(1, 1)), True)

    def test_initial_held_grips_and_deflected_sticks_do_not_arm(self):
        gate = QuestWalkingGate()
        self.assertEqual(gate.command(data(left=(0, -1), grips=(1, 1)), True), ZERO)
        gate.command(data(), True)
        self.assertEqual(gate.command(data(left=(0, -1), grips=(1, 1)), True), ZERO)
        self.assertEqual(gate.command(data(grips=(1, 1)), True), ZERO)
        self.assertGreater(gate.command(data(left=(0, -1), grips=(1, 1)), True)[0], 0)

    def test_directions_dead_zone_and_diagonal_speed_limit(self):
        gate = QuestWalkingGate()
        self.arm(gate)
        self.assertEqual(gate.command(data(left=(.1, -.1), grips=(1, 1)), True), ZERO)
        self.assertEqual(gate.command(data(left=(0, -1), grips=(1, 1)), True), (MAX_SPEED, 0, 0))
        self.assertEqual(gate.command(data(left=(0, 1), grips=(1, 1)), True), (-MAX_BACK, 0, 0))
        vx, vy, yaw = gate.command(data(left=(1, -1), right=(1, 0), grips=(1, 1)), True)
        self.assertLessEqual(math.hypot(vx, vy), MAX_SPEED + 1e-9)
        self.assertLessEqual(abs(vy), MAX_SIDE + 1e-9)
        self.assertEqual(yaw, -MAX_YAW)

    def test_release_disallowed_or_bad_input_stops_and_requires_rearming(self):
        for forbidden in (data(left=(float('nan'), 0), grips=(1, 1)),
                          data(left=(2, 0), grips=(1, 1)), data(grips=(1, 0))):
            gate = QuestWalkingGate()
            self.arm(gate)
            self.assertEqual(gate.command(forbidden, True), ZERO)
        gate = QuestWalkingGate()
        self.arm(gate)
        self.assertEqual(gate.command(data(left=(0, -1), grips=(1, 1)), False), ZERO)
        self.assertEqual(gate.command(data(left=(0, -1), grips=(1, 1)), True), ZERO)

    def driver(self):
        writes = []
        driver = QuestLocomotion(lambda *args: writes.append(args), lambda: 100)
        with patch('teleop.robot_control.quest_locomotion.time.monotonic', return_value=100):
            driver.update(data(), True)
            driver.update(data(grips=(1, 1)), True)
            driver.update(data(left=(0, -1), grips=(1, 1)), True)
        return driver, writes

    def test_watchdog_stops_if_main_loop_stalls_without_another_update(self):
        driver, writes = self.driver()
        driver.tick(100.01)
        self.assertGreater(writes[-1][0], 0)
        driver.tick(100.21)
        self.assertEqual(writes[-1], ZERO)
        self.assertTrue(driver.is_stopped())
        self.assertFalse(driver.gate.engaged)

    def test_stale_source_stops_even_if_main_loop_keeps_updating(self):
        driver, writes = self.driver()
        driver.tick(100.01)
        driver.updated = 100.3
        driver.tick(100.3)
        self.assertEqual(writes[-1], ZERO)

    def test_rpc_failure_latches_fault_and_retries_stop_only(self):
        driver, _ = self.driver()
        writes = []
        def failed_first(*command):
            writes.append(command)
            if len(writes) == 1:
                raise RuntimeError('test RPC timeout')
        driver.send = failed_first
        with self.assertLogs('teleop.robot_control.quest_locomotion', level='ERROR'):
            driver.tick(100.01)
        self.assertIsNotNone(driver.fault)
        driver.tick(100.02)
        self.assertEqual(writes[-1], ZERO)
        self.assertTrue(driver.is_stopped())

    def test_idle_does_not_continuously_override_physical_remote(self):
        writes = []
        driver = QuestLocomotion(lambda *args: writes.append(args), lambda: 100)
        driver.tick(100)
        driver.tick(101)
        self.assertEqual(writes, [])

    def test_close_requests_stop_after_a_nonzero_command(self):
        writes = []
        driver = QuestLocomotion(lambda *args: writes.append(args), lambda: 100)
        driver.last_sent = (MAX_SPEED, 0, 0)
        driver.close()
        driver._run()
        self.assertGreaterEqual(len(writes), 1)  # final stop is repeated
        self.assertTrue(all(w == ZERO for w in writes))

    def test_zero_is_repeated_for_hold_period_then_idle(self):
        from teleop.robot_control.quest_locomotion import ZERO_HOLD
        writes = []
        driver = QuestLocomotion(lambda *args: writes.append(args), lambda: 100.0)
        driver.updated = 100.0
        driver.target = (MAX_SPEED, 0, 0)
        driver.tick(100.01)                      # moving
        driver.updated = 100.02
        driver.target = ZERO
        driver.tick(100.03)                      # first zero
        for t in (100.1, 100.2, 100.3):
            driver.updated = t; driver.tick(t)   # zeros keep coming within the hold
        n = len(writes)
        self.assertGreaterEqual(n, 4)
        self.assertTrue(all(w == ZERO for w in writes[1:]))
        driver.source_clock = lambda: 100.0 + ZERO_HOLD + 5
        later = 100.01 + ZERO_HOLD + 1
        driver.updated = later; driver.tick(later)
        self.assertEqual(len(writes), n)         # idle again: no continuous override

    def test_mode_check(self):
        class C:
            def __init__(s, fsm, ret=0, reach=True):
                s.fsm, s.ret, s.reach, s.set = fsm, ret, reach, []
            def GetFsmId(s): return (0, s.fsm)
            def SetFsmId(s, i):
                s.set.append(i)
                if s.reach: s.fsm = i
                return s.ret
        nosleep = lambda _: None
        c = C(501); ensure_regular_mode(c, sleep=nosleep); self.assertEqual(c.set, [])      # already ok: no command
        c = C(802); ensure_regular_mode(c, sleep=nosleep); self.assertEqual(c.set, [501])    # Running -> Regular
        for bad in (0, 1, 500, 702, 999):                                                    # never auto-switch others
            c = C(bad)
            with self.assertRaises(RuntimeError): ensure_regular_mode(c, sleep=nosleep)
            self.assertEqual(c.set, [])
        with self.assertRaises(RuntimeError): ensure_regular_mode(C(802, ret=3), sleep=nosleep)
        import itertools
        t = itertools.count(0, 3.0)
        with self.assertRaises(RuntimeError):
            ensure_regular_mode(C(802, reach=False), sleep=nosleep, clock=lambda: next(t))

    def test_walking_during_recording_logs_each_rpc_once(self):
        driver, writes = self.driver()
        driver.begin_recording()
        driver.tick(100.01)
        first = driver.recording_snapshot()
        self.assertGreater(first['requested']['velocity'][0], 0)
        self.assertEqual(first['rpc_events'][0]['velocity'], list(writes[0]))
        self.assertEqual(first['rpc_events'][0]['status'], 'returned_no_code')
        self.assertEqual(driver.recording_snapshot()['rpc_events'], [])
        driver.tick(100.02)
        self.assertEqual(len(driver.recording_snapshot()['rpc_events']), 1)
        first['requested']['velocity'][0] = 999
        self.assertLess(driver.requested['velocity'][0], 1)
        json.dumps(first, allow_nan=False)

    def test_rpc_status_and_inflight_are_recorded(self):
        from teleop.robot_control.quest_locomotion import VelocityRPCError
        driver, _ = self.driver()
        def fake_send(*command):
            snapshot = driver.recording_snapshot()
            self.assertIsNotNone(snapshot['rpc_inflight'])
            raise VelocityRPCError(123)
        driver.send = fake_send
        with self.assertLogs('teleop.robot_control.quest_locomotion', level='ERROR'):
            driver.tick(100.01)
        snapshot = driver.recording_snapshot()
        self.assertEqual(snapshot['rpc_events'][0]['api_result'], 123)
        self.assertEqual(snapshot['rpc_events'][0]['status'], 'error')
        self.assertIsNone(snapshot['rpc_inflight'])
        self.assertIsNotNone(snapshot['fault'])

    def test_episode_writer_saves_locomotion_payload(self):
        from teleop.utils.episode_writer import EpisodeWriter
        import numpy as np
        driver, _ = self.driver()
        driver.tick(100.01)
        payload = driver.recording_snapshot()
        with tempfile.TemporaryDirectory() as directory:
            writer = EpisodeWriter(str(Path(directory) / 'task'), rerun_log=False)
            try:
                writer.create_episode()
                writer.add_item(colors={'color_0': np.zeros((4, 4, 3), dtype=np.uint8)},
                                states={}, actions={'body': {'velocity': [.05, 0, 0]}},
                                locomotion=payload)
                writer.save_episode()
            finally:
                writer.close()
            row = json.loads(Path(writer.json_path).read_text())['data'][0]
            self.assertEqual(row['locomotion'], payload)
            self.assertEqual(row['actions']['body']['velocity'], [.05, 0, 0])

    def test_received_body_state_contains_joints_and_imu(self):
        from teleop.robot_control.robot_arm import G1_29_ArmController, DataBuffer
        controller = G1_29_ArmController.__new__(G1_29_ArmController)
        controller.record_body_lock = threading.Lock()
        controller.record_body = None
        controller.lowstate_buffer = DataBuffer()
        message = SimpleNamespace(tick=42, mode_machine=1,
                                  motor_state=[SimpleNamespace(q=.1, dq=.2) for _ in range(35)],
                                  imu_state=SimpleNamespace(quaternion=[1, 0, 0, 0],
                                                            gyroscope=[0, 0, 0],
                                                            accelerometer=[0, 0, 9.81], rpy=[0, 0, 0]))
        controller.lowstate_subscriber = SimpleNamespace(Read=lambda: message)
        with patch('teleop.robot_control.robot_arm.time.sleep', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                controller._subscribe_motor_state()
        snapshot = controller.get_recording_body_state()
        self.assertEqual(len(snapshot['qpos']), 35)
        self.assertEqual(snapshot['robot_tick_raw'], 42)
        self.assertEqual(snapshot['imu']['quaternion'], [1, 0, 0, 0])
        snapshot['qpos'][0] = 999
        self.assertEqual(controller.get_recording_body_state()['qpos'][0], .1)
