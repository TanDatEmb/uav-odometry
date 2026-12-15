import unittest

from odom_sim.harness.world_step import world_step_s, world_with_step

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


if __name__ == '__main__':
    unittest.main()
