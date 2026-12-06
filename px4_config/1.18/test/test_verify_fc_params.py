"""Golden and must-fail tests for px4_config/1.18/verify_fc_params.py and config files (WP-M0-02).

Run: python3 -m unittest discover -s px4_config/1.18/test
"""
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

import yaml

CFG_DIR = pathlib.Path(__file__).resolve().parents[1]
REPO = CFG_DIR.parents[1]
SCRIPT = CFG_DIR / 'verify_fc_params.py'
PARAMS_YAML = CFG_DIR / 'params.yaml'
DDS_YAML = CFG_DIR / 'dds_topics.yaml'
TOPICS_ICD = REPO / 'docs/icd/topics.yaml'

EXPECTED_COMMIT = '226db56fe426bedc5f6cb598f00506b1a8c65bb4'
VER_ALL_GOOD = (
    'HW arch: PX4_FMU_V6X\n'
    f'PX4 git-hash: {EXPECTED_COMMIT}\n'
    'PX4 version: Release 1.18.0 (17957119)\n'
    'PX4 git-branch: uav-odometry/release-1.18\n'
    'OS: NuttX\n'
    'OS version: Release 11.0.0 (184549631)\n'
    'OS git-hash: 0123456789abcdef0123456789abcdef01234567\n'
)
MAVLINK_AUTOPILOT_GOOD = {
    'flight_sw_version': (1 << 24) | (18 << 16) | 0xFF,
    'flight_custom_version': [0, 0, 0, 0xE4, 0x6F, 0xB5, 0x6D, 0x22],
    'middleware_custom_version': [0, 0, 0, 0xE4, 0x6F, 0xB5, 0x6D, 0x22],
}

GOOD_HARDWARE_READBACK = {
    'EKF2_EV_CTRL': 15,
    'EKF2_HGT_REF': 0,
    'EKF2_EV_DELAY': 0.0,
    'EKF2_GPS_CTRL': 2,
    'EKF2_OF_CTRL': 0,
    'EKF2_RNG_CTRL': 0,
    'EKF2_MAG_TYPE': 5,
    'EKF2_BARO_CTRL': 1,
    'EKF2_EV_NOISE_MD': 0,
    'EKF2_EV_QMIN': 0,
    'UXRCE_DDS_SYNCT': 1,
}


def run_verify(readback_path: pathlib.Path, *extra_args: str) -> subprocess.CompletedProcess:
    cmd = [sys.executable, str(SCRIPT), '--readback', str(readback_path), *extra_args]
    return subprocess.run(cmd, capture_output=True, text=True, check=False)


class VerifyFcParamsTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp_dir = pathlib.Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def _write_yaml(self, name: str, data: dict) -> pathlib.Path:
        path = self.tmp_dir / name
        path.write_text(yaml.safe_dump(data))
        return path

    def _write_text(self, name: str, text: str) -> pathlib.Path:
        path = self.tmp_dir / name
        path.write_text(text)
        return path

    def test_golden_hardware_yaml_passes(self):
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        fw = self._write_text('ver.txt', VER_ALL_GOOD)
        res = run_verify(path, '--fw-info', str(fw))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn('PASS', res.stdout)
        self.assertIn('VERIFIED', res.stdout)

    def test_golden_sitl_profile_passes(self):
        data = {'firmware': {'px4_version': '1.18', 'px4_commit': EXPECTED_COMMIT},
                'params': dict(GOOD_HARDWARE_READBACK, UXRCE_DDS_SYNCT=0)}
        path = self._write_yaml('sitl.yaml', data)
        res = run_verify(path, '--profile', 'sitl')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn('PASS', res.stdout)

    def test_golden_px4_params_tsv_and_param_show_formats(self):
        fw = self._write_text('ver_git.txt', (
            f'PX4 git-hash: {EXPECTED_COMMIT}\n'
            'PX4 version: 1.18.0 ff (17957119)\n'
        ))
        tsv_lines = ['# Vehicle-Id Component-Id Name Value Type']
        for name, val in GOOD_HARDWARE_READBACK.items():
            ptype = 9 if isinstance(val, float) else 6
            tsv_lines.append(f'1\t1\t{name}\t{val}\t{ptype}')
        tsv_path = self._write_text('fc.params', '\n'.join(tsv_lines) + '\n')
        res = run_verify(tsv_path, '--fw-info', str(fw))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)

        show_lines = VER_ALL_GOOD.splitlines() + ['Symbols: x = used, + = saved, * = unsaved']
        for idx, (name, val) in enumerate(GOOD_HARDWARE_READBACK.items(), 1):
            show_lines.append(f'x + {name} [{idx},100] : {val}')
        show_path = self._write_text('param_show.txt', '\n'.join(show_lines) + '\n')
        res2 = run_verify(show_path)
        self.assertEqual(res2.returncode, 0, res2.stdout + res2.stderr)

    def test_json_output_contains_audit_fields(self):
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        fw = self._write_text('ver.txt', VER_ALL_GOOD)
        res = run_verify(path, '--fw-info', str(fw), '--json')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        report = json.loads(res.stdout)
        self.assertEqual(report['status'], 'PASS')
        self.assertEqual(report['profile'], 'hardware')
        self.assertTrue(report['firmware_verified'])
        self.assertEqual(report['firmware_source'], 'px4_ver')
        self.assertEqual(report['expected_px4_version'], '1.18')
        self.assertEqual(report['expected_px4_commit'], EXPECTED_COMMIT)
        self.assertEqual(report['actual_px4_version'], '1.18')
        self.assertEqual(report['actual_px4_commit'], EXPECTED_COMMIT)
        self.assertEqual(report['failures'], [])
        self.assertEqual(report['checked'], len(GOOD_HARDWARE_READBACK))

    def test_golden_mavlink_autopilot_version_passes(self):
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        fw = self._write_text('autopilot.json', json.dumps(MAVLINK_AUTOPILOT_GOOD))
        res = run_verify(path, '--fw-info', str(fw), '--json')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        report = json.loads(res.stdout)
        self.assertTrue(report['firmware_verified'])
        self.assertEqual(report['firmware_source'], 'mavlink_autopilot_version')
        self.assertEqual(report['actual_px4_commit'], EXPECTED_COMMIT[:10])

    def test_allow_unverified_fw_flag_allows_offline_param_check(self):
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        res_txt = run_verify(path, '--allow-unverified-fw')
        self.assertEqual(res_txt.returncode, 0, res_txt.stdout + res_txt.stderr)
        self.assertIn('UNVERIFIED', res_txt.stdout)
        res = run_verify(path, '--allow-unverified-fw', '--json')
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        report = json.loads(res.stdout)
        self.assertEqual(report['status'], 'PASS')
        self.assertFalse(report['firmware_verified'])
        self.assertIsNone(report['actual_px4_commit'])
        self.assertIsNone(report['actual_px4_version'])
        self.assertEqual(report['expected_px4_commit'], EXPECTED_COMMIT)

    def test_must_fail_hgt_ref_vision(self):
        """Issue #3 must-fail: EKF2_HGT_REF = 3 (vision) must fail and block arming."""
        data = dict(GOOD_HARDWARE_READBACK, EKF2_HGT_REF=3)
        path = self._write_yaml('bad_hgt.yaml', data)
        res = run_verify(path)
        self.assertNotEqual(res.returncode, 0)
        self.assertIn('FAIL', res.stdout)
        self.assertIn('EKF2_HGT_REF', res.stdout)

    def test_must_fail_ev_delay_nonzero(self):
        """Issue #3 must-fail: EKF2_EV_DELAY != 0 (F3 double delay) must fail."""
        for bad_delay in (50.0, 0.5, -1.0):
            with self.subTest(bad_delay=bad_delay):
                data = dict(GOOD_HARDWARE_READBACK, EKF2_EV_DELAY=bad_delay)
                path = self._write_yaml('bad_delay.yaml', data)
                res = run_verify(path)
                self.assertNotEqual(res.returncode, 0)
                self.assertIn('FAIL', res.stdout)
                self.assertIn('EKF2_EV_DELAY', res.stdout)

    def test_must_fail_wrong_synct_for_profile(self):
        hw_bad = self._write_yaml('hw_bad.yaml', dict(GOOD_HARDWARE_READBACK, UXRCE_DDS_SYNCT=0))
        res_hw = run_verify(hw_bad, '--profile', 'hardware')
        self.assertNotEqual(res_hw.returncode, 0)
        self.assertIn('UXRCE_DDS_SYNCT', res_hw.stdout)

        sitl_bad = self._write_yaml('sitl_bad.yaml', GOOD_HARDWARE_READBACK)
        res_sitl = run_verify(sitl_bad, '--profile', 'sitl')
        self.assertNotEqual(res_sitl.returncode, 0)
        self.assertIn('UXRCE_DDS_SYNCT', res_sitl.stdout)

    def test_must_fail_each_ekf2_param_mismatch(self):
        bad_cases = {
            'EKF2_EV_CTRL': 7,
            'EKF2_GPS_CTRL': 7,
            'EKF2_OF_CTRL': 1,
            'EKF2_RNG_CTRL': 1,
            'EKF2_MAG_TYPE': 0,
            'EKF2_BARO_CTRL': 0,
            'EKF2_EV_NOISE_MD': 1,
            'EKF2_EV_QMIN': 10,
        }
        for name, bad_val in bad_cases.items():
            with self.subTest(param=name, bad_val=bad_val):
                data = dict(GOOD_HARDWARE_READBACK, **{name: bad_val})
                path = self._write_yaml(f'bad_{name}.yaml', data)
                res = run_verify(path)
                self.assertNotEqual(res.returncode, 0)
                self.assertIn(name, res.stdout)

    def test_must_fail_missing_param(self):
        data = dict(GOOD_HARDWARE_READBACK)
        del data['EKF2_EV_CTRL']
        path = self._write_yaml('missing.yaml', data)
        res = run_verify(path)
        self.assertNotEqual(res.returncode, 0)
        self.assertIn('EKF2_EV_CTRL', res.stdout)
        self.assertIn('missing', res.stdout.lower())

    def test_must_fail_nonfinite_and_invalid_values(self):
        for bad_val in (float('nan'), float('inf'), 'not_a_number'):
            with self.subTest(bad_val=bad_val):
                data = dict(GOOD_HARDWARE_READBACK, EKF2_EV_DELAY=bad_val)
                path = self._write_yaml('nan.yaml', data)
                res = run_verify(path)
                self.assertNotEqual(res.returncode, 0)
                self.assertIn('EKF2_EV_DELAY', res.stdout)

    def test_must_fail_empty_readback(self):
        path = self.tmp_dir / 'empty.yaml'
        path.write_text('')
        res = run_verify(path)
        self.assertEqual(res.returncode, 2)
        self.assertIn('empty', res.stderr.lower())

    def test_must_fail_missing_firmware_identity(self):
        """ESER-001-F11 must-fail: params without FC firmware identity fail closed."""
        path = self._write_yaml('fc_only.yaml', GOOD_HARDWARE_READBACK)
        res = run_verify(path)
        self.assertEqual(res.returncode, 1)
        self.assertIn('FAIL', res.stdout)

    def test_must_fail_firmware_commit_and_version_mismatch(self):
        """ESER-001-F11 must-fail: wrong hash, dirty/truncated hash, or wrong PX4 minor."""
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        bad_cases = {
            'wrong_hash': f'PX4 version: Release 1.18.0 (1)\nPX4 git-hash: {"0" * 40}\n',
            'truncated_hash': f'PX4 version: Release 1.18.0 (1)\nPX4 git-hash: {EXPECTED_COMMIT[:10]}\n',
            'dirty_hash': f'PX4 version: Release 1.18.0 (1)\nPX4 git-hash: {EXPECTED_COMMIT}-dirty\n',
            'wrong_version': f'PX4 version: Release 1.17.0 (1)\nPX4 git-hash: {EXPECTED_COMMIT}\n',
        }
        for label, ver_txt in bad_cases.items():
            with self.subTest(case=label):
                fw = self._write_text(f'{label}.txt', ver_txt)
                res = run_verify(path, '--fw-info', str(fw))
                self.assertEqual(res.returncode, 1)
                self.assertIn('FAIL', res.stdout)

    def test_must_fail_mavlink_autopilot_version_and_conflict(self):
        path = self._write_yaml('fc.yaml', GOOD_HARDWARE_READBACK)
        bad_hash = dict(MAVLINK_AUTOPILOT_GOOD, flight_custom_version=[0, 0, 0, 1, 2, 3, 4, 5],
                        middleware_custom_version=[0, 0, 0, 1, 2, 3, 4, 5])
        bad_ver = dict(MAVLINK_AUTOPILOT_GOOD, flight_sw_version=(1 << 24) | (17 << 16) | 0xFF)
        split_ver = dict(MAVLINK_AUTOPILOT_GOOD, middleware_custom_version=[0, 0, 0, 1, 2, 3, 4, 5])
        for label, payload in (('bad_hash', bad_hash), ('bad_ver', bad_ver), ('split', split_ver)):
            with self.subTest(case=label):
                fw = self._write_text(f'{label}.json', json.dumps(payload))
                res = run_verify(path, '--fw-info', str(fw))
                self.assertEqual(res.returncode, 1)
                self.assertIn('FAIL', res.stdout)

        embedded = {'firmware': {'px4_version': '1.18', 'px4_commit': 'a' * 40},
                    'params': GOOD_HARDWARE_READBACK}
        emb_path = self._write_yaml('emb.yaml', embedded)
        fw_ok = self._write_text('fw_ok.txt', VER_ALL_GOOD)
        res_conf = run_verify(emb_path, '--fw-info', str(fw_ok))
        self.assertEqual(res_conf.returncode, 1)
        self.assertIn('conflict', res_conf.stdout.lower())

        dirty_emb = self._write_yaml('dirty_emb.yaml', {
            'firmware': {'px4_version': '1.18', 'px4_commit': f'{EXPECTED_COMMIT}-dirty'},
            'params': GOOD_HARDWARE_READBACK,
        })
        fw_mav = self._write_text('fw_mav.json', json.dumps(MAVLINK_AUTOPILOT_GOOD))
        res_dirty = run_verify(dirty_emb, '--fw-info', str(fw_mav))
        self.assertEqual(res_dirty.returncode, 1)
        self.assertIn('FAIL', res_dirty.stdout)

        split_emb = self._write_text('split_emb.json', json.dumps({
            **split_ver, 'params': GOOD_HARDWARE_READBACK,
        }))
        res_split = run_verify(split_emb, '--fw-info', str(fw_ok))
        self.assertEqual(res_split.returncode, 1)
        self.assertIn('FAIL', res_split.stdout)


class Px4ConfigConsistencyTest(unittest.TestCase):
    def test_params_yaml_metadata_and_citations(self):
        doc = yaml.safe_load(PARAMS_YAML.read_text())
        self.assertEqual(doc['px4_version'], '1.18')
        self.assertEqual(doc['px4_fork'], 'TanDatEmb/PX4-Autopilot')
        self.assertEqual(doc['px4_branch'], 'uav-odometry/release-1.18')
        self.assertEqual(doc['px4_commit'], EXPECTED_COMMIT)
        for name, spec in doc['params'].items():
            self.assertIn('value', spec, name)
            self.assertIn('type', spec, name)
            self.assertTrue(spec.get('refs'), f'{name} missing spec refs')
            self.assertTrue(spec.get('px4_source'), f'{name} missing px4_source')
        for profile in ('hardware', 'sitl'):
            self.assertIn(profile, doc['profiles'])
            self.assertIn('UXRCE_DDS_SYNCT', doc['profiles'][profile])

    def test_dds_topics_yaml_covers_missing_publications_and_matches_icd(self):
        dds = yaml.safe_load(DDS_YAML.read_text())
        pubs = {item['topic']: item for item in dds['publications']}
        expected = {
            '/fmu/out/vehicle_air_data': ('px4_msgs::msg::VehicleAirData', 20.0),
            '/fmu/out/vehicle_magnetometer': ('px4_msgs::msg::VehicleMagnetometer', 15.0),
            '/fmu/out/vehicle_optical_flow': ('px4_msgs::msg::VehicleOpticalFlow', 50.0),
            '/fmu/out/distance_sensor': ('px4_msgs::msg::DistanceSensor', 50.0),
        }
        self.assertEqual(set(pubs.keys()), set(expected.keys()))
        icd = {t['name']: t for t in yaml.safe_load(TOPICS_ICD.read_text())['topics']}
        for topic, (msg_type, rate) in expected.items():
            self.assertEqual(pubs[topic]['type'], msg_type)
            self.assertAlmostEqual(float(pubs[topic]['rate_limit']), rate)
            self.assertIn(topic, icd)
            self.assertEqual(icd[topic]['msg_type'], msg_type.replace('::', '/'))
            self.assertAlmostEqual(float(icd[topic]['rate_hz']), rate)

    def test_icd_fmu_topics_verified_and_versioned(self):
        topics = yaml.safe_load(TOPICS_ICD.read_text())['topics']
        fmu = {t['name']: t for t in topics if t['name'].startswith('/fmu/')}
        self.assertIn('/fmu/out/vehicle_local_position_v1', fmu)
        self.assertNotIn('/fmu/out/vehicle_local_position', fmu)
        for name, row in fmu.items():
            self.assertTrue(row.get('verified'), f'{name} not marked verified')
            self.assertNotEqual(row.get('rate_hz'), 'TBD', f'{name} still TBD')
            self.assertNotIn('todo', row, f'{name} still has todo')


if __name__ == '__main__':
    unittest.main()
