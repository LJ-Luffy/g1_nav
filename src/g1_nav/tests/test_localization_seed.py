"""Initialization retries/acknowledgements, no simulator or hardware SDK."""
import unittest

from g1_nav.simulation.bridge import InitialPoseSeed


class InitialPoseSeedTests(unittest.TestCase):
    def test_delayed_ack_retries_same_request_and_never_resets_after_acceptance(self):
        seed = InitialPoseSeed()
        self.assertTrue(seed.ready(0.))
        seed.sent(123, 0.)
        self.assertFalse(seed.ready(.5))
        self.assertTrue(seed.ready(2.))
        self.assertEqual(seed.request_stamp_ns, 123)
        seed.sent(123, 2.)
        seed.observe(dict(state='seeded', seed_stamp_ns=123))
        self.assertFalse(seed.ready(100.))
        seed.observe(dict(state='rejected', seed_stamp_ns=123))
        self.assertFalse(seed.ready(200.))  # GICP retries scans, not the seed.

    def test_success_before_seed_or_with_lost_ack_stops_startup(self):
        for sent in (False, True):
            seed = InitialPoseSeed()
            if sent: seed.sent(123, 0.)
            seed.observe(dict(state='matched'))
            self.assertFalse(seed.ready(100.))

    def test_tf_rejection_allows_fresh_timestamp_not_repeated_stale_pose(self):
        seed = InitialPoseSeed()
        seed.sent(123, 0.)
        seed.observe(dict(state='seed_rejected', request_stamp_ns=123, seed_stamp_ns=0))
        self.assertIsNone(seed.request_stamp_ns)
        self.assertFalse(seed.ready(.5))
        self.assertTrue(seed.ready(2.))
        seed.sent(456, 2.)
        seed.observe(dict(state='seed_rejected', request_stamp_ns=123, seed_stamp_ns=0))
        self.assertEqual(seed.request_stamp_ns, 456)

    def test_newer_manual_seed_is_not_overwritten_by_delayed_startup(self):
        seed = InitialPoseSeed()
        seed.sent(123, 0.)
        seed.observe(dict(state='seed_superseded', request_stamp_ns=123, seed_stamp_ns=456))
        self.assertFalse(seed.ready(100.))

    def test_manual_seed_before_first_match_disables_automatic_startup(self):
        seed = InitialPoseSeed()
        seed.observe(dict(state='seeded', seed_stamp_ns=123))
        self.assertFalse(seed.ready(100.))


if __name__ == '__main__': unittest.main()
