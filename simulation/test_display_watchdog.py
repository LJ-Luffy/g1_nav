"""The cutaway is display-only; slow simulation must still stop when paused."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from bridge import SimulationDriveWatchdog
from display import apply_mujoco_cutaway


class DisplayAndWatchdogTests(unittest.TestCase):
    def test_only_private_outer_wall_visual_changes_opacity(self):
        names=['corridor_outer_wall_body_0','corridor_outer_wall_body_visual_0',
               'south_wall_body_visual_0','corridor_end_west_body_visual_0']
        model=SimpleNamespace(ngeom=4,geom_rgba=np.ones((4,4)))
        mj=SimpleNamespace(mjtObj=SimpleNamespace(mjOBJ_GEOM=5),mj_id2name=lambda m,t,i:names[i])
        with patch.dict(sys.modules,mujoco=mj):apply_mujoco_cutaway(model,'305')
        np.testing.assert_array_equal(model.geom_rgba[:,3],[1.,.12,1.,1.])

    def test_slow_clock_keeps_fresh_commands_and_pause_stops(self):
        watchdog=SimulationDriveWatchdog()
        self.assertTrue(watchdog.valid(2.,10.,1.99,2.))
        # 0.1 sim seconds took 0.6 real seconds. Fresh data is still valid.
        self.assertTrue(watchdog.valid(2.1,10.6,2.09,2.1))
        self.assertTrue(watchdog.valid(2.1,10.8,2.09,2.1))
        self.assertFalse(watchdog.valid(2.1,10.86,2.09,2.1))

    def test_stale_command_or_odom_and_clock_reset_stop(self):
        watchdog=SimulationDriveWatchdog()
        self.assertFalse(watchdog.valid(3.,10.,2.7,3.))
        self.assertFalse(watchdog.valid(3.1,10.1,3.1,2.8))
        self.assertFalse(watchdog.valid(1.,10.2,1.,1.))
        self.assertTrue(watchdog.valid(1.01,10.21,1.01,1.01))


if __name__=='__main__':unittest.main()
