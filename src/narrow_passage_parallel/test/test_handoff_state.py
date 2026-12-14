import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from narrow_passage_parallel.handoff_state import NarrowPassageHandoff


class HandoffTests(unittest.TestCase):
    def test_normal_approach_verify_takeover_exit_and_resume(self):
        h = NarrowPassageHandoff(required_width_m=0.8, pass_frames=3, exit_frames=3)
        self.assertEqual(h.update(status='NO_GATE', active=False, width_m=0), h.NORMAL_LOCAL)
        self.assertEqual(h.update(status='PASSABLE', active=True, width_m=1.0), h.APPROACHING)
        self.assertEqual(h.command_source, 'nav2')
        self.assertEqual(h.update(status='PASSABLE', active=True, width_m=1.0,
                                  staging_reached=True), h.VERIFYING)
        for _ in range(2):
            self.assertEqual(h.update(status='PASSABLE', active=True, width_m=1.0), h.VERIFYING)
        self.assertEqual(h.update(status='PASSABLE', active=True, width_m=1.0), h.NARROW_TAKEOVER)
        self.assertEqual(h.command_source, 'narrow')
        self.assertEqual(h.update(status='PASSABLE', active=False, width_m=1.0,
                                  exit_clear=True), h.VERIFYING_EXIT)
        for _ in range(2):
            self.assertEqual(h.update(status='NO_GATE', active=False, width_m=0,
                                      exit_clear=True), h.VERIFYING_EXIT)
        self.assertEqual(h.update(status='NO_GATE', active=False, width_m=0,
                                  exit_clear=True), h.NORMAL_LOCAL)
        self.assertEqual(h.command_source, 'nav2')

    def test_not_passable_or_narrower_than_required_never_takes_over(self):
        h = NarrowPassageHandoff(required_width_m=0.8, pass_frames=2)
        h.update(status='PASSABLE', active=True, width_m=0.7)
        h.update(status='PASSABLE', active=True, width_m=0.7, staging_reached=True)
        h.update(status='PASSABLE', active=True, width_m=0.7)
        self.assertEqual(h.state, h.VERIFYING)
        self.assertEqual(h.command_source, 'zero')
        self.assertEqual(h.update(status='GLASS_UNCERTAIN', active=True,
                                  width_m=1.2), h.BLOCKED_HOLD)
        self.assertEqual(h.command_source, 'zero')

    def test_active_takeover_stops_immediately_if_detector_fails(self):
        h = NarrowPassageHandoff(pass_frames=1)
        h.update(status='PASSABLE', active=True, width_m=1.0)
        h.update(status='PASSABLE', active=True, width_m=1.0, staging_reached=True)
        h.update(status='PASSABLE', active=True, width_m=1.0)
        self.assertEqual(h.state, h.NARROW_TAKEOVER)
        self.assertEqual(h.update(status='LIDAR_STALE', active=True,
                                  width_m=1.0), h.BLOCKED_HOLD)


if __name__ == '__main__':
    unittest.main()
