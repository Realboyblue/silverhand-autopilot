# SPDX-License-Identifier: MIT
"""Disarmed single-device expiry. No X server or uinput access."""
import threading
import time
import unittest
from pad import NeutralGuard, NEUTRAL_AFTER


class GuardTest(unittest.TestCase):
    def test_blocked_display_cannot_hold_throttle(self):
        output=[]
        cleared=threading.Event()
        def emit(*args):
            output.append(args)
            if not args: cleared.set()
        with NeutralGuard(emit) as guard:
            guard.send((.2,.8,0.,0),time.monotonic())
            # The foreground loop cannot poll or send while in a blocking call.
            self.assertTrue(cleared.wait(.45))
            self.assertEqual(output,[(.2,.8,0.,0),()])
            with self.assertRaises(ValueError):
                guard.send((0.,1.,0.,0),time.monotonic())
            guard.clear()
            guard.send((0.,0.,.3,0),time.monotonic())
        self.assertFalse(guard.timer.is_alive())
        self.assertEqual(output[-1],())

    def test_no_expired_first_write_or_renewal_after_close(self):
        writes=[]
        with NeutralGuard(lambda *args:writes.append(args)) as guard:
            with self.assertRaises(ValueError):
                guard.send((0.,1.,0.,0),time.monotonic()-NEUTRAL_AFTER)
        with self.assertRaises(ValueError):
            guard.send((0.,1.,0.,0),time.monotonic())
        self.assertEqual(writes,[()])

    def test_clear_cancels_timer_and_never_drives(self):
        writes=[]
        with NeutralGuard(lambda *args:writes.append(args)) as guard:
            guard.send((0.,0.,0.,1),time.monotonic())
            guard.clear()
            with guard.cv:
                self.assertIsNone(guard.until)
                self.assertFalse(guard.tripped)
        self.assertEqual(writes,[(0.,0.,0.,1),(),()])
