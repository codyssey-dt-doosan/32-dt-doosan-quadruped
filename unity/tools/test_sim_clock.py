import unittest
from sim_clock import ClockThrottle


class ClockThrottleTests(unittest.TestCase):
    def test_reduces_notifications_without_accelerating_time(self):
        gate = ClockThrottle(200)
        sent = [ns for ns in range(0, 1_000_000_001, 1_000_000) if gate.accept(ns)]
        self.assertEqual(len(sent), 201)
        self.assertEqual((sent[0], sent[-1]), (0, 1_000_000_000))
        self.assertEqual(set(b-a for a, b in zip(sent, sent[1:])), {5_000_000})

    def test_reset_forward_jumps_and_pause_are_preserved(self):
        gate = ClockThrottle(200)
        self.assertTrue(gate.accept(123_000_000))
        self.assertFalse(gate.accept(123_000_000))
        self.assertFalse(gate.accept(124_000_000))
        self.assertTrue(gate.accept(0))
        self.assertTrue(gate.accept(9_000_000_000))

    def test_invalid_frequency_rejected(self):
        for hz in (0, -1, 1001, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                ClockThrottle(hz)


if __name__ == '__main__':
    unittest.main()
