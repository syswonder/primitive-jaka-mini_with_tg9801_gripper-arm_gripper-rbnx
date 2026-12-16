# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""Unit tests for JakaDriver against a FakeRC stub (no hardware required)."""
import threading
import time
import unittest

import numpy as np

from jaka_arm.driver import (
    JakaDriver,
    ABS,
    GRIPPER_READ_INTERVAL_S,
    GRIPPER_STROKE_M,
)


class FakeGripper:
    def __init__(self, pos, device_state=None):
        self.pos = pos
        self.device_state = device_state
        self.reads = 0
        self.commands = []

    def read_position(self):
        self.reads += 1
        return self.pos

    def read_state(self):
        return self.device_state

    def grip(self, speed):
        self.commands.append(("grip", speed))
        return 0

    def release(self, speed):
        self.commands.append(("release", speed))
        return 0


class FakeRC:
    """Minimal jkrc.RC stand-in: record calls, echo targets as feedback."""

    def __init__(self, joints=None, tcp=None):
        self.joints = list(joints) if joints else [0.0] * 6
        self.tcp = tcp or ((0.5, 0.0, 0.3), (0.0, 3.14159, 0.0))
        self.joint_move_calls = []
        self.linear_move_calls = []
        self.ik_calls = []
        self.enable_calls = 0
        self.abort_calls = 0
        # [errcode, inpos, powered_on, enabled, rapidrate,
        #  protective_stop, emergency_stop]
        self.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        self.estop = False

    def get_actual_joint_position(self):
        return (0, list(self.joints))

    def get_actual_tcp_position(self):
        (x, y, z), (rx, ry, rz) = self.tcp
        return (0, [x * 1000.0, y * 1000.0, z * 1000.0, rx, ry, rz])

    def joint_move(self, rad, abs_flag, is_block, speed):
        self.joint_move_calls.append((list(rad), abs_flag, is_block, speed))
        self.joints = list(rad)
        return (0,)

    def linear_move(self, pose, abs_flag, is_block, speed):
        self.linear_move_calls.append((list(pose), abs_flag, is_block, speed))
        self.tcp = ((pose[0] / 1000.0, pose[1] / 1000.0, pose[2] / 1000.0),
                    (pose[3], pose[4], pose[5]))
        return (0,)

    def kine_inverse(self, ref_rad, pose):
        self.ik_calls.append((list(ref_rad), list(pose)))
        return (0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def enable_robot(self):
        self.enable_calls += 1
        self.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        return (0,)

    def motion_abort(self):
        self.abort_calls += 1
        return (0,)

    def get_robot_status(self):
        if self.robot_status is None:
            return (1,)
        return self.robot_status

    def is_in_estop(self):
        return (0, self.estop)


def make_driver(fake_rc, gripper_pos=None):
    d = JakaDriver(ip="127.0.0.1")
    d._rc = fake_rc
    d._connected = True
    d._gripper = FakeGripper(gripper_pos) if gripper_pos is not None else None
    return d


def read_gripper_now(d):
    """Force a fresh gripper read (bypassing the driver's read cache)."""
    d._gripper_open_m_mono = None
    return d.get_gripper_open_m()


class TestGripperNormalization(unittest.TestCase):
    def test_reverse_travel(self):
        # Measured travel: 0 = open, 1000 = closed
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        self.assertAlmostEqual(read_gripper_now(d), GRIPPER_STROKE_M, places=6)
        d._gripper.read_position = lambda: 1000
        self.assertAlmostEqual(read_gripper_now(d), 0.0, places=6)
        d._gripper.read_position = lambda: 500
        self.assertAlmostEqual(read_gripper_now(d), GRIPPER_STROKE_M / 2, places=6)

    def test_forward_travel(self):
        d = make_driver(FakeRC(), gripper_pos=1000)
        d._gripper_open_pos, d._gripper_close_pos = 1000, 0
        self.assertAlmostEqual(read_gripper_now(d), GRIPPER_STROKE_M, places=6)

    def test_out_of_range_clips(self):
        d = make_driver(FakeRC(), gripper_pos=1500)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        self.assertAlmostEqual(read_gripper_now(d), 0.0, places=6)
        d._gripper.read_position = lambda: -100
        self.assertAlmostEqual(read_gripper_now(d), GRIPPER_STROKE_M, places=6)


class TestGripperReadCache(unittest.TestCase):
    def test_within_interval_serves_cached_value(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        first = d.get_gripper_open_m()
        self.assertEqual(d._gripper.reads, 1)
        d._gripper.pos = 1000  # would read differently if re-read
        self.assertEqual(d.get_gripper_open_m(), first)
        self.assertEqual(d._gripper.reads, 1)

    def test_rereads_after_interval(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        d.get_gripper_open_m()
        d._gripper.pos = 1000
        d._gripper_open_m_mono = time.monotonic() - GRIPPER_READ_INTERVAL_S - 1.0
        self.assertAlmostEqual(d.get_gripper_open_m(), 0.0, places=6)
        self.assertEqual(d._gripper.reads, 2)

    def test_failed_read_backs_off(self):
        d = make_driver(FakeRC())
        d._gripper = FakeGripper(None)
        self.assertIsNone(d.get_gripper_open_m())
        self.assertIsNone(d.get_gripper_open_m())  # no immediate retry
        self.assertEqual(d._gripper.reads, 1)


class TestGripperSnapshot(unittest.TestCase):
    """One acquisition round feeds robonix/primitive/gripper/state."""

    def test_reports_gap_state_and_round_start(self):
        d = make_driver(FakeRC(), gripper_pos=500)
        d._gripper.device_state = 2
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        before = time.monotonic()
        opening, device_state, acquired = d.get_gripper_snapshot()
        self.assertAlmostEqual(opening, GRIPPER_STROKE_M / 2, places=6)
        self.assertEqual(device_state, 2)
        self.assertGreaterEqual(acquired, before)
        self.assertLessEqual(acquired, time.monotonic())

    def test_failed_read_reports_invalid_but_keeps_cache(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        d.get_gripper_snapshot()
        d._gripper.pos = None
        opening, device_state, _ = d.get_gripper_snapshot()
        self.assertIsNone(opening)          # contract: width invalidated
        self.assertIsNone(device_state)
        self.assertAlmostEqual(d.get_cached_gripper_open_m(), GRIPPER_STROKE_M,
                               places=6)   # joint stream keeps the last reading

    def test_cached_reader_never_touches_the_bus(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_open_pos, d._gripper_close_pos = 0, 1000
        d.get_gripper_snapshot()
        reads = d._gripper.reads
        self.assertAlmostEqual(d.get_cached_gripper_open_m(), GRIPPER_STROKE_M,
                               places=6)
        self.assertEqual(d._gripper.reads, reads)

    def test_not_connected_returns_none(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._connected = False
        self.assertIsNone(d.get_gripper_snapshot())


class TestGripperCommands(unittest.TestCase):
    def test_explicit_speeds_reach_the_device(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        self.assertTrue(d.grip_with_speed(1200))
        self.assertTrue(d.release_with_speed(900))
        self.assertEqual(d._gripper.commands,
                         [("grip", 1200), ("release", 900)])

    def test_binary_setter_uses_configured_speed(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._gripper_speed = 1100
        self.assertTrue(d.set_gripper_open_m(GRIPPER_STROKE_M))
        self.assertTrue(d.set_gripper_open_m(0.0))
        self.assertEqual(d._gripper.commands,
                         [("release", 1100), ("grip", 1100)])

    def test_not_connected_rejects(self):
        d = make_driver(FakeRC(), gripper_pos=0)
        d._connected = False
        self.assertFalse(d.grip_with_speed(1100))
        self.assertFalse(d.release_with_speed(1100))
        self.assertEqual(d._gripper.commands, [])


class TestJointLimits(unittest.TestCase):
    def test_out_of_limit_rejected(self):
        rc = FakeRC()
        d = make_driver(rc)
        target = [0.0, np.radians(200.0), 0.0, 0.0, 0.0, 0.0]  # j2 > 125
        self.assertFalse(d.move_joints_rad(target))
        self.assertEqual(rc.joint_move_calls, [])

    def test_in_limit_accepted(self):
        rc = FakeRC()
        d = make_driver(rc)
        target = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.assertTrue(d.move_joints_rad(target))
        self.assertEqual(len(rc.joint_move_calls), 1)
        rad, abs_flag, is_block, speed = rc.joint_move_calls[0]
        self.assertEqual(rad, target)
        self.assertEqual(abs_flag, ABS)
        self.assertFalse(is_block)  # non-blocking; wait is poll-based
        self.assertGreater(speed, 0)

    def test_wrist_flip(self):
        flipped = JakaDriver._wrist_flip([10.0, 20.0, 30.0, 40.0, 50.0, 60.0])
        self.assertEqual(flipped, [10.0, 20.0, 30.0, -140.0, -50.0, 240.0])


class TestMovePose(unittest.TestCase):
    def test_linear_path_when_not_singular(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        self.assertTrue(d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0]))
        self.assertEqual(len(rc.linear_move_calls), 1)
        pose, abs_flag, is_block, speed = rc.linear_move_calls[0]
        self.assertEqual(pose[:3], [300.0, 0.0, 200.0])
        self.assertEqual(pose[3:], [0.0, 0.0, 0.0])
        self.assertEqual(abs_flag, ABS)
        self.assertFalse(is_block)
        self.assertGreater(speed, 0)

    def test_singular_start_falls_back_to_ik(self):
        # j5 = 0 (home): Cartesian planner cannot start, must use IK + joints
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = make_driver(rc)
        self.assertTrue(d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0]))
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(len(rc.ik_calls), 1)
        self.assertEqual(len(rc.joint_move_calls), 1)
        for actual, expected in zip(rc.joint_move_calls[0][0],
                                    [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], strict=True):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_linear_path_does_not_fall_back_to_ik(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        rc.linear_move = lambda *args, **kwargs: (1,)
        d = make_driver(rc)
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertEqual(rc.ik_calls, [])
        self.assertEqual(rc.joint_move_calls, [])

    def test_linear_path_rejected_near_singularity(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = make_driver(rc)
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(rc.ik_calls, [])
        self.assertEqual(rc.joint_move_calls, [])

    def test_free_path_skips_linear_move(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        self.assertTrue(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="free")
        )
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(len(rc.ik_calls), 1)
        self.assertEqual(len(rc.joint_move_calls), 1)

    def test_invalid_path_rejected(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        with self.assertRaises(ValueError):
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="joint")


class TestMotionSerialization(unittest.TestCase):
    def test_concurrent_moves_are_serialized(self):
        class BlockingRC(FakeRC):
            def __init__(self):
                super().__init__()
                self.first_started = threading.Event()
                self.release_first = threading.Event()
                self.calls = 0

            def joint_move(self, rad, abs_flag, is_block, speed):
                self.calls += 1
                if self.calls == 1:
                    self.first_started.set()
                    self.release_first.wait(timeout=2.0)
                self.joints = list(rad)
                return (0,)

        rc = BlockingRC()
        d = make_driver(rc)
        t1 = threading.Thread(
            target=d.move_joints_rad, args=([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],)
        )
        t1.start()
        self.assertTrue(rc.first_started.wait(timeout=1.0))
        t2 = threading.Thread(
            target=d.move_joints_rad, args=([0.2, 0.0, 0.0, 0.0, 0.0, 0.0],)
        )
        t2.start()
        time.sleep(0.05)
        self.assertEqual(rc.calls, 1)  # second move must wait for the first
        rc.release_first.set()
        t1.join(timeout=2.0)
        t2.join(timeout=2.0)
        self.assertEqual(rc.calls, 2)

    def test_stop_motion_aborts_wait(self):
        class StuckRC(FakeRC):
            def joint_move(self, rad, abs_flag, is_block, speed):
                self.joint_move_calls.append((list(rad), abs_flag, is_block, speed))
                return (0,)  # accepted but joints never move

        rc = StuckRC()
        d = make_driver(rc)
        d._move_timeout_s = 5.0
        results = []
        t = threading.Thread(
            target=lambda: results.append(
                d.move_joints_rad([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
            )
        )
        t.start()
        time.sleep(0.05)
        start = time.monotonic()
        d.stop_motion()
        t.join(timeout=1.0)
        self.assertFalse(t.is_alive())
        self.assertEqual(results, [False])
        self.assertLess(time.monotonic() - start, 1.0)
        self.assertEqual(rc.abort_calls, 1)


class TestRobotStatus(unittest.TestCase):
    def test_enabled_is_queried_not_cached(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 1, 1, 0, 0.0, 0, 0])
        self.assertIs(d.is_enabled(), False)
        rc.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        self.assertIs(d.is_enabled(), True)

    def test_enabled_uses_enabled_field_not_inpos(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 0, 1, 1, 0.0, 0, 0])  # inpos=0, enabled=1
        self.assertIs(d.is_enabled(), True)

    def test_protective_stop_reported_as_fault(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 1, 1, 1, 0.0, 1, 0])
        enabled, faults = d.get_robot_status()
        self.assertTrue(enabled)
        self.assertIn("protective stop", faults)

    def test_status_query_failure_is_unknown(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = None
        self.assertIsNone(d.is_enabled())

    def test_estop_reported_as_fault(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.estop = True
        enabled, faults = d.get_robot_status()
        self.assertTrue(enabled)
        self.assertIn("emergency stop", faults)

    def test_enable_once_issues_request(self):
        rc = FakeRC()
        rc.robot_status = (0, [0, 1, 1, 0, 0.0, 0, 0])
        d = make_driver(rc)
        self.assertFalse(d.is_enabled())
        self.assertTrue(d.enable_once())
        self.assertEqual(rc.enable_calls, 1)
        self.assertTrue(d.is_enabled())


if __name__ == "__main__":
    unittest.main()
