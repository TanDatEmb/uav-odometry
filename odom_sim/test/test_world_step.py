import unittest

import pathlib

from odom_sim.harness.sitl_gate import STEP_TORQUE_RADPS2, STEP_WORLD
from odom_sim.harness.world_step import observed_step_ns, world_step_s, world_with_step

WORLD = ('<physics type="ode"><max_step_size>0.004</max_step_size>'
         '<real_time_factor>1.0</real_time_factor>'
         '<real_time_update_rate>250</real_time_update_rate></physics>')


class WorldStepTest(unittest.TestCase):
    def test_reads_and_rewrites_step_and_rate(self):
        self.assertEqual(world_step_s(WORLD), 0.004)
        out = world_with_step(WORLD, 0.001)
        self.assertEqual(world_step_s(out), 0.001)
        self.assertIn('<real_time_update_rate>1000</real_time_update_rate>', out)
        self.assertIn('<real_time_factor>1.0</real_time_factor>', out)

    def test_must_fail_missing_duplicate_or_bad_step(self):
        for bad in ('<world/>', WORLD + WORLD):
            with self.assertRaises(ValueError):
                world_step_s(bad)
        with self.assertRaises(ValueError):
            world_with_step(WORLD, 0.0)
        with self.assertRaises(ValueError):
            world_with_step(WORLD.replace('real_time_update_rate', 'x'), 0.001)

    def test_comments_infinite_step_and_observed_step(self):
        commented = '<!-- <max_step_size>0.1</max_step_size> -->' + WORLD
        self.assertEqual(world_step_s(commented), 0.004)
        with self.assertRaises(ValueError):
            world_with_step(commented, 0.001)  # would edit a comment: refused
        with self.assertRaises(ValueError):
            world_with_step(WORLD, float('inf'))
        ms = 1_000_000
        self.assertEqual(observed_step_ns([17 * ms, 4 * ms, 17 * ms]), 1 * ms)
        self.assertEqual(observed_step_ns([20 * ms, 4 * ms]), 4 * ms)  # a 4 ms world is seen
        self.assertEqual(observed_step_ns([]), 0)

    def test_step_world_constants_match_the_sdf(self):
        text = pathlib.Path(STEP_WORLD).read_text()
        self.assertIn('<torque>0 0 0.5</torque>', text)
        self.assertIn('<izz>1</izz>', text)
        self.assertEqual(STEP_TORQUE_RADPS2, 0.5)


if __name__ == '__main__':
    unittest.main()
