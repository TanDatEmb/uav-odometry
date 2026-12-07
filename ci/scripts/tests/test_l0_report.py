"""Golden and must-fail tests for ci/scripts/l0_report.py and L0 reproducibility (Issue #12)."""
import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = pathlib.Path(__file__).resolve().parents[1]
REPO = SCRIPTS.parents[1]
REPORT = SCRIPTS / 'l0_report.py'
RUN_L0 = REPO / 'ci/run_l0.sh'
DOCKERFILE = REPO / 'ci/Dockerfile.l0'
WORKFLOW = REPO / '.github/workflows/l0_pr_fast.yml'

ALL_STEPS = [
    'ci_tests', 'px4_config_tests', 'odom_tools_tests', 'boundaries', 'rt_hotloop', 'icd_adr',
    'se_registers', 'clang_format', 'odom_core_tsan', 'odom_core_asan', 'clang_tidy',
    'livox_decoder_sanitizers', 'livox_driver_ros2',
]


def _write_steps(path: pathlib.Path, rows: list):
    path.write_text(''.join(f'{sid}\t{st}\t{dur}\n' for sid, st, dur in rows))


def _run_report(steps: pathlib.Path, out: pathlib.Path, *extra: str) -> subprocess.CompletedProcess:
    cmd = [sys.executable, str(REPORT), '--steps', str(steps), '--output', str(out),
           '--commit', 'deadbeefcafebabe1234567890abcdef12345678', *extra]
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


class L0ReportTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = pathlib.Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_golden_all_steps_pass(self):
        steps = self.tmp / 'steps.tsv'
        out = self.tmp / 'report.json'
        _write_steps(steps, [(s, 'PASS', 1.25) for s in ALL_STEPS])
        res = _run_report(steps, out, '--ros-distro', 'jazzy')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        doc = json.loads(out.read_text())
        self.assertEqual(doc['schema_version'], 1)
        self.assertEqual(doc['status'], 'PASS')
        self.assertTrue(doc['ros2_verified'])
        self.assertEqual(doc['ros_distro'], 'jazzy')
        self.assertEqual(len(doc['steps']), len(ALL_STEPS))

    def test_must_fail_step_failure_or_unallowed_skip(self):
        steps = self.tmp / 'fail.tsv'
        out = self.tmp / 'fail.json'
        rows = [(s, 'FAIL' if s == 'clang_tidy' else 'PASS', 0.5) for s in ALL_STEPS]
        _write_steps(steps, rows)
        res = _run_report(steps, out)
        self.assertEqual(res.returncode, 1)
        self.assertEqual(json.loads(out.read_text())['status'], 'FAIL')

        skip_rows = [(s, 'SKIPPED' if s == 'livox_driver_ros2' else 'PASS', 0.5) for s in ALL_STEPS]
        _write_steps(steps, skip_rows)
        res_skip = _run_report(steps, out)
        self.assertEqual(res_skip.returncode, 1)

        res_opt = _run_report(steps, out, '--allow-no-ros2')
        self.assertEqual(res_opt.returncode, 0, res_opt.stdout + res_opt.stderr)
        doc_opt = json.loads(out.read_text())
        self.assertEqual(doc_opt['status'], 'PASS_NO_ROS2')
        self.assertFalse(doc_opt['ros2_verified'])

    def test_must_fail_missing_required_step(self):
        for drop in ('livox_decoder_sanitizers', 'se_registers'):
            with self.subTest(missing=drop):
                steps = self.tmp / f'miss_{drop}.tsv'
                out = self.tmp / f'miss_{drop}.json'
                _write_steps(steps, [(s, 'PASS', 0.5) for s in ALL_STEPS if s != drop])
                res = _run_report(steps, out)
                self.assertEqual(res.returncode, 1)
                self.assertIn(drop, res.stdout + res.stderr)

    def test_preflight_fail_closed_without_ros2_and_explicit_opt_out(self):
        env_bad = dict(os.environ, L0_PREFLIGHT_ONLY='1', ROS_SETUP='/nonexistent/setup.bash',
                       ALLOW_NO_ROS2='0')
        res_bad = subprocess.run(['bash', str(RUN_L0)], env=env_bad, capture_output=True,
                                 text=True, check=False)
        self.assertNotEqual(res_bad.returncode, 0)
        self.assertIn('ALLOW_NO_ROS2=1', res_bad.stderr + res_bad.stdout)

        env_ok = dict(env_bad, ALLOW_NO_ROS2='1')
        res_ok = subprocess.run(['bash', str(RUN_L0)], env=env_ok, capture_output=True,
                                text=True, check=False)
        self.assertEqual(res_ok.returncode, 0, res_ok.stdout + res_ok.stderr)

    def test_repro_container_and_workflow_define_livox_driver(self):
        self.assertTrue(DOCKERFILE.is_file(), 'missing ci/Dockerfile.l0')
        df = DOCKERFILE.read_text()
        self.assertIn('FROM ros:jazzy-ros-base', df)
        self.assertIn('colcon', df)

        wf = yaml.safe_load(WORKFLOW.read_text())
        self.assertIn('livox_driver', wf['jobs'])
        lv = wf['jobs']['livox_driver']
        self.assertIn('ros:jazzy-ros-base', str(lv.get('container', '')))
        steps_text = '\n'.join(str(s) for s in lv.get('steps', []))
        self.assertIn('colcon', steps_text)
        self.assertIn('l0_report.py', steps_text)

    def test_must_fail_run_step_intermediate_error_and_stale_report_finalize(self):
        # P1 regression: intermediate command failure inside a multi-command step function
        # (e.g. ASan fails while TSan succeeds) must fail the step, not report PASS.
        script = (
            'set -euo pipefail\n'
            'STEPS_FILE="$(mktemp)"\n'
            + re.search(r'^run_step\(\)\s*\{.*?^\}', RUN_L0.read_text(), re.M | re.S).group(0)
            + '\n_pair() { false; true; }\n'
            'run_step livox_decoder_sanitizers "pair" _pair\n'
        )
        res = subprocess.run(['bash', '-c', script], capture_output=True, text=True, check=False)
        self.assertNotEqual(res.returncode, 0)

        # P2 regression: failed L0 step overwrites stale PASS JSON with FAIL status.
        fake_repo = self.tmp / 'repo'
        (fake_repo / 'ci/scripts').mkdir(parents=True)
        (fake_repo / 'build').mkdir()
        for rel in ('ci/run_l0.sh', 'ci/scripts/l0_report.py'):
            dst = fake_repo / rel
            dst.write_text((REPO / rel).read_text())
            dst.chmod(0o755)
        (fake_repo / 'ci/scripts/tests').mkdir()
        (fake_repo / 'ci/scripts/tests/test_ok.py').write_text(
            'import unittest\nclass T(unittest.TestCase):\n'
            '  def test_fail(self): self.fail("injected")\n')
        stale = fake_repo / 'build/l0_report_unknown.json'
        stale.write_text('{"status": "PASS"}\n')
        env = dict(os.environ, ALLOW_NO_ROS2='1')
        res_fail = subprocess.run(['bash', str(fake_repo / 'ci/run_l0.sh')], cwd=fake_repo,
                                  env=env, capture_output=True, text=True, check=False)
        self.assertNotEqual(res_fail.returncode, 0)
        doc = json.loads(stale.read_text())
        self.assertEqual(doc['status'], 'FAIL')
        self.assertEqual(doc['steps']['ci_tests']['status'], 'FAIL')


if __name__ == '__main__':
    unittest.main()
