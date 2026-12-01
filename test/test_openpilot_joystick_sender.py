#!/usr/bin/env python3
"""Tests of openpilot/openpilot_joystick_sender.py's session ID, and of its messages reaching the relay's checks.

Needs no ROS 2: the sender's ROS 2 and ZMQ imports get stand-ins. The round trip through the capnp schema in cereal/
needs pycapnp, which the bridge venv has, and is skipped without it:
  .venv/bin/python3 test/test_openpilot_joystick_sender.py
"""

import os
import sys
import threading
import time
import types
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import comma_joystick_relay as relay  # noqa: E402

try:
    import capnp
except ImportError:
    capnp = None

S = 1_000_000_000  # ns
MS = 1_000_000  # ns


def import_sender():
    """The sender's module, with stand-ins for ROS 2, ZMQ and openpilot's cereal (the schema in cereal/ with pycapnp)"""
    stubs = {name: mock.MagicMock() for name in (
        'rclpy', 'rclpy.executors', 'rclpy.node', 'rclpy.qos', 'zmq', 'rcl_interfaces', 'rcl_interfaces.msg',
        'openpilot_ros2_bridge', 'openpilot_ros2_bridge.msg')}
    stubs['rclpy.node'].Node = object  # so that the node stays a class with its own methods
    stubs['cereal'] = types.SimpleNamespace(
        log=capnp.load(os.path.join(ROOT, 'cereal', 'log.capnp')) if capnp else mock.MagicMock())
    with mock.patch.dict(sys.modules, stubs), mock.patch.object(sys, 'path', [os.path.join(ROOT, 'openpilot')] + sys.path):
        import openpilot_joystick_sender
    return openpilot_joystick_sender


sender = import_sender()


class SessionTest(unittest.TestCase):
    """The session ID: random for each start of the node, and new after the PC slept."""

    def updates(self, readings):
        """The buttons after each slept_ns() reading; the first one is taken when the session starts"""
        with mock.patch.object(sender, 'slept_ns', side_effect=readings):
            session = sender.Session()
            return [session.buttons] + [session.update() for _ in readings[1:]]

    def test_layout(self):
        buttons = sender.Session().update()
        self.assertEqual(len(buttons), 1 + relay.SESSION_BITS)
        self.assertIs(buttons[0], False)  # True cancels the cruise control on openpilot 0.9.5 to 0.9.7
        self.assertTrue(all(isinstance(button, bool) for button in buttons))
        self.assertEqual(relay.session_of(buttons), tuple(buttons[1:]))

    def test_new_session_for_each_start(self):
        self.assertNotEqual(sender.Session().buttons, sender.Session().buttons)

    def test_same_session_while_awake(self):
        # A reading comes out low when the thread was interrupted between the two clocks, never high
        updates = self.updates([5 * S, 5 * S, 5 * S - 3 * MS, 5 * S, 5 * S + 1000])
        self.assertTrue(all(buttons == updates[0] for buttons in updates))

    def test_new_session_after_sleep(self):
        updates = self.updates([5 * S, 5 * S, 35 * S, 35 * S, 35 * S - 2 * MS])
        self.assertEqual(updates[1], updates[0])
        self.assertNotEqual(updates[2], updates[0])
        self.assertTrue(all(buttons == updates[2] for buttons in updates[2:]))

    def test_short_sleeps_add_up(self):
        updates = self.updates([0, 4 * MS, 8 * MS, 12 * MS, 12 * MS])
        self.assertTrue(all(buttons == updates[0] for buttons in updates[:3]))
        self.assertNotEqual(updates[3], updates[0])
        self.assertEqual(updates[4], updates[3])


@unittest.skipIf(capnp is None, "needs pycapnp")
class RoundTripTest(unittest.TestCase):
    """The sender's send(), through the capnp schema in cereal/, into the relay's checks."""

    def send(self, node):
        sent = []
        node.sock = types.SimpleNamespace(send=lambda data, flags: sent.append(data))
        sender.OpenPilotJoystickSender.send(node)
        with sender.log.Event.from_bytes(sent[0]) as event:
            return relay.command_of(event)

    def test_to_relay(self):
        node = types.SimpleNamespace(lock=threading.Lock(), axes=(0.5, -0.25), received=time.monotonic(), timeout=0.25,
                                     report=lambda *args: None, session=sender.Session())
        axes, session, delay = self.send(node)
        self.assertEqual(axes, [0.5, -0.25])
        self.assertEqual(session, tuple(node.session.buttons[1:]))
        # Both ends use this machine's CLOCK_MONOTONIC_RAW, so the delay is just how long that took
        self.assertGreaterEqual(delay, 0)
        self.assertLess(delay, S)
        self.assertTrue(relay.Freshness().fresh(delay, time.monotonic(), session))
        self.assertEqual(self.send(node)[1], session)


if __name__ == '__main__':
    unittest.main()
