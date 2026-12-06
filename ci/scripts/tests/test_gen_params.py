"""Golden and must-fail tests for gen_params.py and compile-time type guards (WP-M0-03).

Run: python3 -m unittest discover -s ci/scripts/tests
"""
import pathlib
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = pathlib.Path(__file__).resolve().parents[1]
REPO = SCRIPTS.parents[1]
GEN = SCRIPTS / 'gen_params.py'
PARAMS_YAML = REPO / 'docs/icd/params_m15.yaml'
CORE_INC = REPO / 'odom_core/include'


def run_gen(yaml_path: pathlib.Path, out_path: pathlib.Path, *extra: str):
    cmd = [sys.executable, str(GEN), '--input', str(yaml_path), '--output', str(out_path), *extra]
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


def syntax_check_cpp(snippet: str, include_dirs):
    cmd = [
        'g++', '-std=c++17', '-fno-exceptions', '-fno-rtti',
        '-Wall', '-Wextra', '-Wpedantic', '-Wshadow', '-Wconversion', '-Werror',
        '-fsyntax-only', '-x', 'c++', '-',
    ]
    for inc in include_dirs:
        cmd.extend(['-I', str(inc)])
    return subprocess.run(cmd, input=snippet, capture_output=True, text=True, check=False)


class GenParamsTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = pathlib.Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_golden_generates_valid_cpp_header(self):
        out = self.tmp / 'odom_core/types/params_generated.hpp'
        res = run_gen(PARAMS_YAML, out)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        text = out.read_text()
        self.assertIn('kHuberK', text)
        self.assertIn('kHuberConsistencyC', text)
        self.assertIn('0.8214', text)
        self.assertIn('kNBlind', text)
        self.assertIn('kGravityModel', text)
        self.assertIn('kSVox', text)
        # Re-running with --check passes when up to date.
        chk = run_gen(PARAMS_YAML, out, '--check')
        self.assertEqual(chk.returncode, 0, chk.stdout + chk.stderr)
        # Generated header compiles cleanly under rule 10 flags.
        comp = syntax_check_cpp('#include "odom_core/types/params_generated.hpp"\n', [self.tmp])
        self.assertEqual(comp.returncode, 0, comp.stderr)
        # CMake install rules must also ship the build-time generated header.
        cmake_text = (REPO / 'odom_core/CMakeLists.txt').read_text()
        self.assertIn(
            'install(FILES "${ODOM_PARAMS_HDR}" DESTINATION include/odom_core/types)',
            cmake_text,
        )

    def test_must_fail_null_duyet(self):
        doc = {'schema_version': 1, 'params': [
            {'name': 'bad_duyet', 'value': None, 'unit': 'm', 'status': 'DUYET', 'section': 'M1'},
        ]}
        yml = self.tmp / 'bad.yaml'
        yml.write_text(yaml.safe_dump(doc))
        res = run_gen(yml, self.tmp / 'out.hpp')
        self.assertNotEqual(res.returncode, 0)
        self.assertIn('bad_duyet', res.stderr)

    def test_must_fail_duplicate_param_name(self):
        doc = {'schema_version': 1, 'params': [
            {'name': 'dup_x', 'value': 1.0, 'unit': 'm', 'status': 'TREO', 'section': 'M1'},
            {'name': 'dup_x', 'value': 2.0, 'unit': 'm', 'status': 'TREO', 'section': 'M1'},
        ]}
        yml = self.tmp / 'dup.yaml'
        yml.write_text(yaml.safe_dump(doc))
        res = run_gen(yml, self.tmp / 'out.hpp')
        self.assertNotEqual(res.returncode, 0)
        self.assertIn('dup_x', res.stderr)

    def test_must_fail_value_outside_range(self):
        doc = {'schema_version': 1, 'params': [
            {'name': 'out_p', 'value': 99, 'range': [1, 10], 'unit': '1',
             'status': 'TREO', 'section': 'M1'},
        ]}
        yml = self.tmp / 'range.yaml'
        yml.write_text(yaml.safe_dump(doc))
        res = run_gen(yml, self.tmp / 'out.hpp')
        self.assertNotEqual(res.returncode, 0)
        self.assertIn('out_p', res.stderr)

    def test_must_fail_compile_time_type_guards(self):
        """Must-fail: cross-domain timestamps, wrong frames, unset TREO, bad cap, nodiscard."""
        gen_root = self.tmp / 'gen'
        out = gen_root / 'odom_core/types/params_generated.hpp'
        res = run_gen(PARAMS_YAML, out)
        self.assertEqual(res.returncode, 0, res.stderr)
        incs = [CORE_INC, gen_root]

        good = (
            '#include "odom_core/types/timestamps.hpp"\n'
            '#include "odom_core/types/frames.hpp"\n'
            '#include "odom_core/types/result.hpp"\n'
            '#include "odom_core/types/spsc_queue.hpp"\n'
            '#include "odom_core/types/params_generated.hpp"\n'
            'using namespace uav_odom::types;\n'
            'int f() {\n'
            '  auto d = PtpTimeNs{20} - PtpTimeNs{10};\n'
            '  auto p = Transform<FrameO, FrameI>{} * Vec3<FrameI>{};\n'
            '  SpscQueue<int, 4> q;\n'
            '  auto rc = q.try_push(1);\n'
            '  return (d.ns() > 0 && p.x() == 0.0 && rc == ErrorCode::kOk && '
            'uav_odom::params::kHuberK.value > 0.0) ? 0 : 1;\n'
            '}\n'
        )
        ok = syntax_check_cpp(good, incs)
        self.assertEqual(ok.returncode, 0, ok.stderr)

        bad_cases = {
            'cross_time_domain_sub': (
                '#include "odom_core/types/timestamps.hpp"\n'
                'using namespace uav_odom::types;\n'
                'auto bad() { return Px4TimeNs{20} - PtpTimeNs{10}; }\n'
            ),
            'frame_mismatch_transform': (
                '#include "odom_core/types/frames.hpp"\n'
                'using namespace uav_odom::types;\n'
                'auto bad() { return Transform<FrameO, FrameI>{} * Vec3<FrameL>{}; }\n'
            ),
            'frame_mismatch_compose': (
                '#include "odom_core/types/frames.hpp"\n'
                'using namespace uav_odom::types;\n'
                'auto bad() { return Transform<FrameO, FrameI>{} * Transform<FrameB, FrameL>{}; }\n'
            ),
            'null_treo_value_access': (
                '#include "odom_core/types/params_generated.hpp"\n'
                'double bad() { return uav_odom::params::kSVox.value; }\n'
            ),
            'spsc_non_power_of_two': (
                '#include "odom_core/types/spsc_queue.hpp"\n'
                'uav_odom::types::SpscQueue<int, 3> bad;\n'
            ),
            'discarded_nodiscard_result': (
                '#include "odom_core/types/spsc_queue.hpp"\n'
                'void bad() { uav_odom::types::SpscQueue<int, 4> q; q.try_push(1); }\n'
            ),
        }
        for name, snippet in bad_cases.items():
            with self.subTest(case=name):
                bad_res = syntax_check_cpp(snippet, incs)
                self.assertNotEqual(bad_res.returncode, 0, f'{name} unexpectedly compiled!')


    def test_custom_namespace_and_must_fail_invalid_namespace(self):
        out = self.tmp / 'livox_driver/params_generated.hpp'
        res = run_gen(PARAMS_YAML, out, '--namespace', 'livox_driver::params')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        comp = syntax_check_cpp(
            '#include "livox_driver/params_generated.hpp"\n'
            'static_assert(livox_driver::params::kLivoxScanMaxPoints.value == 50000);\n'
            'static_assert(livox_driver::params::kLivoxStaleTimeout.value > 0.0);\n',
            [self.tmp],
        )
        self.assertEqual(comp.returncode, 0, comp.stderr)
        bad = run_gen(PARAMS_YAML, self.tmp / 'bad_ns.hpp', '--namespace', 'bad;ns')
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn('namespace', bad.stderr)


if __name__ == '__main__':
    unittest.main()
