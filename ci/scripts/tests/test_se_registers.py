"""Golden and must-fail tests for ci/scripts/check_se_registers.py (ESER-002)."""
import copy
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = pathlib.Path(__file__).resolve().parents[1]
REPO = SCRIPTS.parents[1]
CHECKER = SCRIPTS / 'check_se_registers.py'
REGISTERS = REPO / 'docs/se/registers.yaml'


def run_check(root: pathlib.Path) -> subprocess.CompletedProcess:
    cmd = [sys.executable, str(CHECKER), '--root', str(root)]
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


class SeRegistersTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self._tmp.name)
        (self.root / 'docs/se').mkdir(parents=True)
        (self.root / 'docs/icd').mkdir(parents=True)
        shutil.copyfile(REPO / 'docs/icd/params_m15.yaml', self.root / 'docs/icd/params_m15.yaml')
        self.base = yaml.safe_load(REGISTERS.read_text())

    def tearDown(self):
        self._tmp.cleanup()

    def _write_doc(self, doc: dict):
        (self.root / 'docs/se/registers.yaml').write_text(yaml.safe_dump(doc, sort_keys=False))

    def test_golden_repo_registers_pass(self):
        res = run_check(REPO)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn('0 error(s)', res.stdout)

    def test_must_fail_verified_closed_without_evidence_or_approver(self):
        doc = copy.deepcopy(self.base)
        doc['review_findings'][0]['status'] = 'Verified Closed'
        doc['review_findings'][0].pop('verification_evidence', None)
        doc['review_findings'][0].pop('closed_by', None)
        self._write_doc(doc)
        res = run_check(self.root)
        self.assertEqual(res.returncode, 1)
        self.assertIn('ESER-001-F01', res.stdout + res.stderr)

    def test_must_fail_risk_accepted_without_approver(self):
        doc = copy.deepcopy(self.base)
        doc['risks_and_hazards'][0]['status'] = 'RISK_ACCEPTED'
        doc['risks_and_hazards'][0]['evidence'] = 'some test'
        self._write_doc(doc)
        res = run_check(self.root)
        self.assertEqual(res.returncode, 1)
        self.assertIn('HAZ-01', res.stdout + res.stderr)

    def test_must_fail_verified_assumption_without_evidence(self):
        doc = copy.deepcopy(self.base)
        doc['assumptions'][0]['status'] = 'VERIFIED'
        self._write_doc(doc)
        res = run_check(self.root)
        self.assertEqual(res.returncode, 1)
        self.assertIn('ASM-01', res.stdout + res.stderr)

    def test_must_fail_exceeded_budget_marked_pass(self):
        doc = copy.deepcopy(self.base)
        doc['budgets'][0]['measured'] = 0.08
        doc['budgets'][0]['status'] = 'PASS'
        self._write_doc(doc)
        res = run_check(self.root)
        self.assertEqual(res.returncode, 1)
        self.assertIn('BDG-01', res.stdout + res.stderr)

    def test_treo_and_target_tbd_budget_semantics(self):
        doc = copy.deepcopy(self.base)
        doc['budgets'][3]['measured'] = 51.0  # BDG-04 (TREO t_t2_p99=50ms) stays diagnostic
        doc['budgets'][3]['status'] = 'TRACKED'
        self._write_doc(doc)
        res_diag = run_check(self.root)
        self.assertEqual(res_diag.returncode, 0, res_diag.stdout + res_diag.stderr)

        doc_pass = copy.deepcopy(self.base)
        doc_pass['budgets'][3]['measured'] = 30.0
        doc_pass['budgets'][3]['status'] = 'PASS'  # TREO cannot yield PASS!
        self._write_doc(doc_pass)
        res_pass = run_check(self.root)
        self.assertEqual(res_pass.returncode, 1)
        self.assertIn('BDG-04', res_pass.stdout + res_pass.stderr)

        doc_tbd = copy.deepcopy(self.base)
        doc_tbd['budgets'][6]['allowable'] = 80.0  # Unapproved invented limit on TARGET_TBD
        self._write_doc(doc_tbd)
        res_tbd = run_check(self.root)
        self.assertEqual(res_tbd.returncode, 1)
        self.assertIn('BDG-07', res_tbd.stdout + res_tbd.stderr)

    def test_must_fail_missing_finding_or_duplicate_id(self):
        for fid in ('ESER-001-F10', 'ESER-002-A06'):
            with self.subTest(missing=fid):
                doc = copy.deepcopy(self.base)
                doc['review_findings'] = [f for f in doc['review_findings'] if f['id'] != fid]
                self._write_doc(doc)
                res = run_check(self.root)
                self.assertEqual(res.returncode, 1)
                self.assertIn(fid, res.stdout + res.stderr)

        doc2 = copy.deepcopy(self.base)
        doc2['requirements'].append(copy.deepcopy(doc2['requirements'][0]))
        self._write_doc(doc2)
        res2 = run_check(self.root)
        self.assertEqual(res2.returncode, 1)
        self.assertIn('duplicate', (res2.stdout + res2.stderr).lower())


if __name__ == '__main__':
    unittest.main()
