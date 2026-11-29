"""The mode check must only ever auto-switch 802 -> 501, and send nothing otherwise."""
import itertools
import unittest

from g1kit import robot_mode


class FakeRobot:
    def __init__(self, fsm, set_returns=0, reaches_target=True):
        self.fsm, self.set_returns, self.reaches_target = fsm, set_returns, reaches_target
        self.sent = []

    def GetFsmId(self):
        return 0, self.fsm

    def SetFsmId(self, fsm_id):
        self.sent.append(fsm_id)
        if self.reaches_target:
            self.fsm = fsm_id
        return self.set_returns


def no_sleep(_seconds):
    pass


class EnsureRegularModeTest(unittest.TestCase):
    def test_already_regular_sends_nothing(self):
        robot = FakeRobot(501)
        self.assertEqual(robot_mode.ensure_regular_mode(robot, allow_switch=True, sleep=no_sleep), 501)
        self.assertEqual(robot.sent, [])

    def test_running_mode_is_switched_when_allowed(self):
        robot = FakeRobot(802)
        self.assertEqual(robot_mode.ensure_regular_mode(robot, allow_switch=True, sleep=no_sleep), 501)
        self.assertEqual(robot.sent, [501])

    def test_running_mode_is_not_switched_when_read_only(self):
        robot = FakeRobot(802)
        with self.assertRaises(robot_mode.ModeError):
            robot_mode.ensure_regular_mode(robot, allow_switch=False, sleep=no_sleep)
        self.assertEqual(robot.sent, [])

    def test_every_other_mode_is_refused_without_sending(self):
        for fsm in (0, 1, 2, 500, 702, 999):
            robot = FakeRobot(fsm)
            with self.assertRaises(robot_mode.ModeError, msg=f"fsm {fsm}"):
                robot_mode.ensure_regular_mode(robot, allow_switch=True, sleep=no_sleep)
            self.assertEqual(robot.sent, [], f"fsm {fsm}")

    def test_rejected_switch_command_is_an_error(self):
        with self.assertRaises(robot_mode.ModeError):
            robot_mode.ensure_regular_mode(FakeRobot(802, set_returns=3), allow_switch=True, sleep=no_sleep)

    def test_timeout_if_robot_never_reaches_regular(self):
        ticks = itertools.count(0, 3.0)  # each clock() call jumps 3 s
        with self.assertRaises(robot_mode.ModeError):
            robot_mode.ensure_regular_mode(
                FakeRobot(802, reaches_target=False), allow_switch=True, sleep=no_sleep, clock=lambda: next(ticks)
            )


if __name__ == "__main__":
    unittest.main()
