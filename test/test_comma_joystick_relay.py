#!/usr/bin/env python3
"""Tests of scripts/comma_joystick_relay.py's check for late commands (Freshness), on synthetic delays.

Needs no openpilot. Run: python3 test/test_comma_joystick_relay.py
"""

import math
import os
import random
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import comma_joystick_relay as relay  # noqa: E402

PERIOD = 0.01  # s between messages: the sender sends at 100 Hz
LATENCY = 0.005  # s the fastest delivery takes


class Link:
    """The PC's sender, the network and the two clocks, feeding a Freshness.

    The PC's clock reads `offset` s plus `drift` s per s more than the Comma's. Messages arrive in the order they were
    sent, as over TCP.
    """

    def __init__(self, offset=1234.5, drift=0.0, session='A'):
        self.freshness = relay.Freshness()
        self.offset, self.drift, self.session = offset, drift, session
        self.arrived = -math.inf

    def run(self, start, end, latency):
        """Sends from start to end s, each message taking latency(sent) s. Returns (sent, fresh) for each."""
        results = []
        for i in range(round((end - start) / PERIOD)):
            sent = start + i * PERIOD
            self.arrived = max(self.arrived, sent + latency(sent))
            delay = round((self.arrived - (sent + self.offset + self.drift * sent)) * 1e9)
            results.append((sent, self.freshness.fresh(delay, self.arrived, self.session)))
        return results


def steady(sent):
    return LATENCY


def all_fresh(results):
    return all(fresh for _, fresh in results)


def none_fresh(results):
    return not any(fresh for _, fresh in results)


class FreshnessTest(unittest.TestCase):

    def test_steady_latency(self):
        # With up to 40 ms of jitter, and the PC's clock far behind or ahead of the Comma's
        for offset in (-86400.0, 3600.0):
            with self.subTest(offset=offset):
                rng = random.Random(1)
                self.assertTrue(all_fresh(Link(offset=offset).run(0, 600, lambda sent: LATENCY + rng.uniform(0, 0.04))))

    def test_stall_with_backlog(self):
        # Wi-Fi stalls at 60 s; what was sent meanwhile arrives in a burst when it's back
        for stall in (2.0, 10.0):
            with self.subTest(stall=stall):
                back = 60 + stall
                results = Link().run(0, back + 60, lambda sent: back - sent + LATENCY if 60 <= sent < back else LATENCY)
                for sent, fresh in results:
                    if 60 <= sent < back - 0.15:
                        self.assertFalse(fresh, f"sent at {sent:.2f} s, arrived at {back} s")
                    elif not back - 0.15 <= sent < back - 0.05:  # around the 0.1 s limit
                        self.assertTrue(fresh, f"sent at {sent:.2f} s")

    def test_lasting_rise_in_latency(self):
        # The delay rises by more than MAX_LATE at 60 s and stays up, as on a Wi-Fi network busy with other traffic.
        # It's dropped long past 3 s, until the reference has risen as far at CLOCK_DRIFT: 0.3 s after 300 s.
        for rise in (0.15, 0.3, 1.0):
            with self.subTest(rise=rise):
                # By arrival, rise / CLOCK_DRIFT s after the last fast delivery; these arrive `rise` s after sending
                caught_up = 60 + rise / relay.CLOCK_DRIFT - rise
                results = Link().run(0, caught_up + 30, lambda sent: LATENCY + (rise if sent >= 60 else 0))
                self.assertTrue(all_fresh(r for r in results if r[0] < 60))
                self.assertTrue(none_fresh(r for r in results if 60 <= r[0] < caught_up - 0.1))
                self.assertTrue(all_fresh(r for r in results if r[0] >= caught_up + 0.1))

    def test_big_lasting_rise_in_latency(self):
        # 10 s more, for 10 minutes: never taken for the PC's clock jumping
        results = Link().run(0, 660, lambda sent: LATENCY + (10.0 if sent >= 60 else 0))
        self.assertTrue(none_fresh(r for r in results if r[0] >= 60))

    def test_rise_within_max_late(self):
        self.assertTrue(all_fresh(Link().run(0, 120, lambda sent: LATENCY + (0.08 if sent >= 60 else 0))))

    def test_pc_reboot(self):
        # The PC was up for an hour. It reboots at 60 s, in 45 s, so its clock now reads 3705 s less, and its
        # sender starts a new session: the first message of the new session already counts
        link = Link(offset=3600.0)
        self.assertTrue(all_fresh(link.run(0, 60, steady)))
        link.offset, link.session = -105.0, 'B'
        self.assertTrue(all_fresh(link.run(105, 165, steady)))

    def test_quick_pc_reboot(self):
        # Rebooted 20 s after it booted: the clock jumps by only 45 s, which counts the same
        link = Link(offset=20.0)
        self.assertTrue(all_fresh(link.run(0, 10, steady)))
        link.offset, link.session = -25.0, 'B'
        self.assertTrue(all_fresh(link.run(25, 85, steady)))

    def test_pc_slept(self):
        # The PC slept for 30 s, which its clock didn't count; its sender starts a new session when it wakes up
        link = Link()
        self.assertTrue(all_fresh(link.run(0, 60, steady)))
        link.offset -= 30.0
        link.session = 'B'
        self.assertTrue(all_fresh(link.run(90, 150, steady)))

    def test_sender_restart(self):
        # A new session without a clock jump: as before
        link = Link()
        self.assertTrue(all_fresh(link.run(0, 60, steady)))
        link.session = 'B'
        self.assertTrue(all_fresh(link.run(62, 120, steady)))

    def test_new_session_starts_over_from_its_first_message(self):
        # Even if that one came late: later ones count against it, and faster ones lower it again
        link = Link()
        self.assertTrue(all_fresh(link.run(0, 60, steady)))
        link.session = 'B'
        self.assertTrue(all_fresh(link.run(62, 70, lambda sent: LATENCY + 0.5)))
        self.assertTrue(none_fresh(link.run(71, 80, lambda sent: LATENCY + 0.65)))
        self.assertTrue(all_fresh(link.run(81, 90, steady)))
        self.assertTrue(none_fresh(link.run(91, 100, lambda sent: LATENCY + 0.15)))

    def test_reboot_without_session_ids(self):
        # A sender without session IDs is one session: the relay can't tell its PC rebooted, so it keeps dropping
        link = Link(offset=3600.0, session=None)
        self.assertTrue(all_fresh(link.run(0, 60, steady)))
        link.offset = -105.0
        self.assertTrue(none_fresh(link.run(105, 705, steady)))

    def test_clock_drift(self):
        # Crystal clocks drift apart by well under 0.2 ms/s: followed either way, with jitter, here 0.72 s in an hour
        for drift in (-2e-4, 2e-4):
            with self.subTest(drift=drift):
                rng = random.Random(2)
                link = Link(drift=drift)
                self.assertTrue(all_fresh(link.run(0, 3600, lambda sent: LATENCY + rng.uniform(0, 0.03))))

    def test_latency_creep_slower_than_clock_drift(self):
        # Followed too, which the README says: 0.5 ms/s, so 0.3 s more after 10 minutes
        self.assertTrue(all_fresh(Link().run(0, 660, lambda sent: LATENCY + max(sent - 60, 0) * 5e-4)))

    def test_latency_creep_faster_than_clock_drift(self):
        # 2 ms/s from 60 s on: dropped once it adds up to MAX_LATE, after 50 s, and as long as it goes on
        results = Link().run(0, 240, lambda sent: LATENCY + max(sent - 60, 0) * 2e-3)
        self.assertTrue(all_fresh(r for r in results if r[0] < 109))
        self.assertTrue(none_fresh(r for r in results if r[0] > 111))


class SessionOfTest(unittest.TestCase):

    def test_session_id(self):
        rng = random.Random(3)
        bits = [rng.getrandbits(1) == 1 for _ in range(relay.SESSION_BITS)]
        self.assertEqual(relay.session_of([False] + bits), tuple(bits))

    def test_no_session_id(self):
        # Older senders send [False], openpilot's own joystick tools none; anything but 1 + SESSION_BITS is no ID
        for buttons in ([], [False], [True], [False] * relay.SESSION_BITS, [False] * (relay.SESSION_BITS + 2)):
            with self.subTest(buttons=len(buttons)):
                self.assertIsNone(relay.session_of(buttons))


class FakeEvent:
    """What command_of reads of a capnp Event"""

    def __init__(self, service, log_mono_time, axes=(), buttons=()):
        self.service, self.logMonoTime = service, log_mono_time
        self.testJoystick = types.SimpleNamespace(axes=list(axes), buttons=list(buttons))

    def which(self):
        return self.service


class CommandOfTest(unittest.TestCase):

    def test_joystick(self):
        buttons = [False] + [True] * relay.SESSION_BITS
        sent = relay.clock_ns() - 5_000_000
        axes, session, delay = relay.command_of(FakeEvent('testJoystick', sent, [0.25, -1.0], buttons))
        self.assertEqual(axes, [0.25, -1.0])
        self.assertEqual(session, (True,) * relay.SESSION_BITS)
        self.assertGreaterEqual(delay, 5_000_000)
        self.assertLess(delay, 1_000_000_000)

    def test_other_service(self):
        self.assertEqual(relay.command_of(FakeEvent('carState', relay.clock_ns())), ([], None, 0))


if __name__ == '__main__':
    unittest.main()
