"""Golden and must-fail tests for the CI check scripts (N7: a tool is trusted only when it
reports FAIL on a known-bad input). Run: python3 -m unittest discover -s ci/scripts/tests"""
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

SCRIPTS = pathlib.Path(__file__).resolve().parents[1]
REPO = SCRIPTS.parents[1]


def run(script, root, *args):
    cmd = [sys.executable, str(SCRIPTS / script), '--root', str(root), *args]
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


def write(root, rel, text):
    path = pathlib.Path(root) / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def git(root, *args):
    subprocess.run(['git', '-C', str(root), *args], check=True, capture_output=True)


class TempRepo(unittest.TestCase):
    def setUp(self):
        self.root = pathlib.Path(tempfile.mkdtemp())
        git(self.root, 'init', '-q', '-b', 'main')
        git(self.root, 'config', 'user.email', 't@t')
        git(self.root, 'config', 'user.name', 't')

    def tearDown(self):
        shutil.rmtree(self.root)

    def commit(self, msg):
        git(self.root, 'add', '-A')
        git(self.root, 'commit', '-q', '-m', msg)


class Boundaries(TempRepo):
    def test_clean_core_passes(self):
        write(self.root, 'odom_core/src/a.cpp', '#include <cstdint>\n#include "odom_core/x.hpp"\n')
        self.assertEqual(run('check_boundaries.py', self.root).returncode, 0)

    def test_must_fail_rclcpp_in_core(self):
        write(self.root, 'odom_core/src/a.cpp', '#include <rclcpp/rclcpp.hpp>\n')
        result = run('check_boundaries.py', self.root)
        self.assertEqual(result.returncode, 1)
        self.assertIn('rclcpp/rclcpp.hpp', result.stdout)

    def test_must_fail_driver_includes_core(self):
        write(self.root, 'livox_driver/src/a.cpp', '#include "odom_core/types.hpp"\n')
        self.assertEqual(run('check_boundaries.py', self.root).returncode, 1)


class HotLoop(TempRepo):
    def test_clean_hot_path_passes(self):
        write(self.root, 'odom_core/src/a.cpp',
              'void f() {\n// RT_HOT_BEGIN\nint x = 1; (void)x;\n// RT_HOT_END\n}\n')
        self.assertEqual(run('check_rt_hotloop.py', self.root).returncode, 0)

    def test_must_fail_new_in_hot_path(self):
        write(self.root, 'odom_core/src/a.cpp',
              '// RT_HOT_BEGIN\nint* p = new int(1);\n// RT_HOT_END\n')
        self.assertEqual(run('check_rt_hotloop.py', self.root).returncode, 1)

    def test_must_fail_mutex_and_unclosed(self):
        write(self.root, 'odom_core/src/a.cpp', '// RT_HOT_BEGIN\nstd::lock_guard<std::mutex> g(m);\n')
        result = run('check_rt_hotloop.py', self.root)
        self.assertEqual(result.returncode, 1)
        self.assertIn('not closed', result.stdout)

    def test_allocation_outside_hot_path_allowed(self):
        write(self.root, 'odom_core/src/a.cpp', 'int* p = new int(1);\n')
        self.assertEqual(run('check_rt_hotloop.py', self.root).returncode, 0)


class IcdAndAdr(TempRepo):
    def setUp(self):
        super().setUp()
        shutil.copytree(REPO / 'docs/icd', self.root / 'docs/icd')
        self.commit('base')
        git(self.root, 'checkout', '-q', '-b', 'feature')

    def edit_params(self, old, new):
        path = self.root / 'docs/icd/params_m15.yaml'
        text = path.read_text()
        self.assertIn(old, text)
        path.write_text(text.replace(old, new, 1))

    def test_unchanged_passes(self):
        self.assertEqual(run('check_icd_and_adr.py', self.root, '--base', 'main').returncode, 0)

    def test_must_fail_duyet_change_without_adr(self):
        self.edit_params('value: 1.345,', 'value: 1.5,')
        self.commit('change huber')
        result = run('check_icd_and_adr.py', self.root, '--base', 'main')
        self.assertEqual(result.returncode, 1)
        self.assertIn('huber_k', result.stdout)

    def test_duyet_change_with_accepted_adr_passes(self):
        self.edit_params('value: 1.345,', 'value: 1.5,')
        write(self.root, 'docs/adr/ADR-0009-huber.md', '# ADR\n- Status: Accepted\n')
        self.commit('change huber with adr')
        self.assertEqual(run('check_icd_and_adr.py', self.root, '--base', 'main').returncode, 0)

    def test_proposed_adr_is_not_enough(self):
        self.edit_params('value: 1.345,', 'value: 1.5,')
        write(self.root, 'docs/adr/ADR-0009-huber.md', '# ADR\n- Status: Proposed\n')
        self.commit('change huber, adr proposed')
        self.assertEqual(run('check_icd_and_adr.py', self.root, '--base', 'main').returncode, 1)

    def test_treo_change_passes(self):
        self.edit_params('{name: s_max, value: 4.0,', '{name: s_max, value: 3.0,')
        self.commit('tune treo')
        self.assertEqual(run('check_icd_and_adr.py', self.root, '--base', 'main').returncode, 0)

    def test_must_fail_promote_treo_to_duyet_without_adr(self):
        self.edit_params('{name: s_max, value: 4.0, unit: "1", status: TREO,',
                         '{name: s_max, value: 4.0, unit: "1", status: DUYET,')
        self.commit('promote s_max')
        result = run('check_icd_and_adr.py', self.root, '--base', 'main')
        self.assertEqual(result.returncode, 1)
        self.assertIn('s_max', result.stdout)

    def test_must_fail_add_duyet_without_adr(self):
        path = self.root / 'docs/icd/params_m15.yaml'
        path.write_text(path.read_text() + '  - {name: new_gate, value: 1.0, unit: m, '
                        'status: DUYET, section: M9}\n')
        self.commit('add duyet')
        result = run('check_icd_and_adr.py', self.root, '--base', 'main')
        self.assertEqual(result.returncode, 1)
        self.assertIn('new_gate', result.stdout)

    def test_add_treo_passes(self):
        path = self.root / 'docs/icd/params_m15.yaml'
        path.write_text(path.read_text() + '  - {name: new_gate, value: null, unit: m, '
                        'status: TREO, section: M9}\n')
        self.commit('add treo')
        self.assertEqual(run('check_icd_and_adr.py', self.root, '--base', 'main').returncode, 0)

    def test_must_fail_duyet_without_value(self):
        self.edit_params('value: 1.345,', 'value: null,')
        write(self.root, 'docs/adr/ADR-0009-x.md', '- Status: Accepted\n')
        self.commit('null duyet')
        result = run('check_icd_and_adr.py', self.root, '--base', 'main')
        self.assertEqual(result.returncode, 1)


class RuleBot(TempRepo):
    TITLE = 'feat(odom_core): add spsc ring [WP-M0-03]'
    BRANCH = 'feat/m0-wp03-types-spsc'

    def setUp(self):
        super().setUp()
        write(self.root, 'README.md', 'x\n')
        self.commit('base')
        git(self.root, 'checkout', '-q', '-b', 'feature')

    def bot(self, title=None, branch=None):
        return run('review_bot.py', self.root, '--base', 'main',
                   '--title', title or self.TITLE, '--branch', branch or self.BRANCH)

    def test_good_pr_passes(self):
        write(self.root, 'odom_core/src/a.cpp', 'int a = 1;\n')
        write(self.root, 'odom_core/test/test_a.cpp', 'int t = 1;\n')
        write(self.root, 'docs/results/WP-M0-03.md', 'ok\n')
        self.commit('good')
        self.assertEqual(self.bot().returncode, 0, self.bot().stdout)

    def test_must_fail_bad_title_and_branch(self):
        result = self.bot(title='Update stuff', branch='my-branch')
        self.assertEqual(result.returncode, 1)
        self.assertIn('PR title', result.stdout)
        self.assertIn('branch', result.stdout)

    def test_must_fail_code_without_test_and_evidence(self):
        write(self.root, 'odom_core/src/a.cpp', 'int a = 1;\n')
        self.commit('code only')
        result = self.bot()
        self.assertIn('without a test', result.stdout)
        self.assertIn('docs/results', result.stdout)

    def test_must_fail_oversize_and_forbidden(self):
        write(self.root, 'odom_core/src/big.cpp', 'int a = 1;\n' * 501)
        write(self.root, 'logs/run.mcap', 'x')
        write(self.root, 'odom_core/src/n.cpp', 'int ' + 'x' * 40 + ' = 1;\n')
        self.commit('bad')
        result = self.bot()
        self.assertIn('max 400', result.stdout)
        self.assertIn('max 500', result.stdout)
        self.assertIn('forbidden file', result.stdout)
        self.assertIn('longer than 36', result.stdout)

    def test_owner_size_label_turns_only_pr_size_into_warning(self):
        write(self.root, 'odom_core/src/a.cpp', 'int a = 1;\n' * 300)
        write(self.root, 'odom_core/src/b.cpp', 'int b = 1;\n' * 300)
        write(self.root, 'odom_core/test/test_a.cpp', 'int t = 1;\n')
        write(self.root, 'docs/results/WP-M0-03.md', 'ok\n')
        self.commit('big but split in files')
        blocked = self.bot()
        self.assertEqual(blocked.returncode, 1)
        self.assertIn('::error::PR adds 600 code lines', blocked.stdout)
        allowed = run('review_bot.py', self.root, '--base', 'main', '--title', self.TITLE,
                      '--branch', self.BRANCH, '--labels', 'kind:feature, size:owner-approved')
        self.assertEqual(allowed.returncode, 0, allowed.stdout)
        self.assertIn('::warning::PR adds 600 code lines', allowed.stdout)

    def test_must_fail_size_label_does_not_lift_file_limit(self):
        write(self.root, 'odom_core/src/big.cpp', 'int a = 1;\n' * 401)
        write(self.root, 'odom_core/test/test_a.cpp', 'int t = 1;\n')
        write(self.root, 'docs/results/WP-M0-03.md', 'ok\n')
        self.commit('big file')
        result = run('review_bot.py', self.root, '--base', 'main', '--title', self.TITLE,
                     '--branch', self.BRANCH, '--labels', 'size:owner-approved')
        self.assertEqual(result.returncode, 1)
        self.assertIn('max 400', result.stdout)


if __name__ == '__main__':
    unittest.main()
