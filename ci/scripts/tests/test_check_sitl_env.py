import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_sitl_env import problems  # noqa: E402

NOBLE = 'NAME="Ubuntu"\nID=ubuntu\nVERSION_ID="24.04"\n'


class CheckSitlEnvTest(unittest.TestCase):
    def test_project_platform_passes(self):
        self.assertEqual(problems(NOBLE, True, '8.16.0\n'), [])

    def test_must_fail_other_platforms(self):
        for args in ((NOBLE.replace('24.04', '22.04'), True, '8.16.0'),
                     (NOBLE.replace('ID=ubuntu', 'ID=debian'), True, '8.16.0'),
                     (NOBLE, False, '8.16.0'),
                     (NOBLE, True, '7.9.0'),
                     (NOBLE, True, '18.0.0'),
                     (NOBLE, True, '')):
            self.assertEqual(len(problems(*args)), 1, args)


if __name__ == '__main__':
    unittest.main()
