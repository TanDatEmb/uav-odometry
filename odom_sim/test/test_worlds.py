"""Golden and must-fail tests for the ENV-A…H Gazebo worlds (spec "Môi trường", N7)."""
import pathlib
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from odom_sim.worlds.build_worlds import ENVIRONMENTS, check_world, world_sdf, write_worlds


def break_world(text, find, drop):
    root = ET.fromstring(text)
    world = root.find('world')
    for child in list(world.findall(find)):
        if drop(child):
            world.remove(child)
    return ET.tostring(root, encoding='unicode')


class WorldTest(unittest.TestCase):
    def test_all_eight_environments_pass_their_check(self):
        self.assertEqual(sorted(ENVIRONMENTS), [f'env_{c}' for c in 'abcdefgh'])
        for name in ENVIRONMENTS:
            self.assertEqual(check_world(name, world_sdf(name)), [], name)

    def test_output_is_deterministic(self):
        for name in ENVIRONMENTS:
            self.assertEqual(world_sdf(name), world_sdf(name), name)

    def test_must_fail_missing_feature_blocked_takeoff_and_missing_header(self):
        text = world_sdf('env_a')
        no_wires = break_world(text, 'model', lambda m: m.get('name').startswith('wire'))
        self.assertTrue(check_world('env_a', no_wires))
        blocked = text.replace('</world>', '<model name="x"><pose>0.5 0 1 0 0 0</pose></model></world>')
        self.assertTrue(check_world('env_a', blocked))
        wide = text.replace('</world>', '<model name="hall"><pose>10 0 5 0 0 0</pose><link name="l">'
                            '<collision name="c"><geometry><box><size>30 30 10</size></box></geometry>'
                            '</collision></link></model></world>')
        self.assertTrue(check_world('env_a', wide))  # centred 10 m away but covering the take-off point
        no_gps = break_world(text, 'spherical_coordinates', lambda _: True)
        self.assertTrue(check_world('env_a', no_gps))

    def test_water_has_no_visible_surface(self):
        world = ET.fromstring(world_sdf('env_d')).find('world')
        ground = next(m for m in world.findall('model') if m.get('name') == 'ground')
        self.assertIsNotNone(ground.find('link/collision'))
        self.assertIsNone(ground.find('link/visual'))

    @unittest.skipUnless(shutil.which('gz'), 'gz not installed')
    def test_gz_accepts_every_world_and_rejects_a_broken_one(self):
        out = pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_worlds_'))
        for path in write_worlds(out):
            result = subprocess.run(['gz', 'sdf', '-k', str(path)], capture_output=True, text=True)
            self.assertIn('Valid', result.stdout, f'{path.name}: {result.stderr}')
        bad = out / 'bad.sdf'
        bad.write_text('<sdf version="1.9"><world name="bad"><model></model></world></sdf>')
        result = subprocess.run(['gz', 'sdf', '-k', str(bad)], capture_output=True, text=True)
        self.assertNotIn('Valid', result.stdout)


if __name__ == '__main__':
    unittest.main()
