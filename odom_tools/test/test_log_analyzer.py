"""Golden and must-fail tests for odom_tools.log_analyzer (M16, F16)."""
import pathlib, struct, tempfile, unittest, zlib
from odom_tools.log_analyzer import MAGIC, REQUIRED_BOOT_FIELDS, analyze_mcap, main


def _rec(op: int, payload: bytes) -> bytes:
    return struct.pack('<BQ', op, len(payload)) + payload


def _s(val: str) -> bytes:
    b = val.encode('utf-8')
    return struct.pack('<I', len(b)) + b


def _kv(d: dict) -> bytes:
    body = b''.join(_s(k) + _s(str(v)) for k, v in d.items())
    return struct.pack('<I', len(body)) + body


def _valid_boot_meta() -> dict:
    return {
        'git_commit': 'deadbeef', 'git_dirty': 'false', 'build_flags': '-O2',
        'cpu_arch': 'x86_64', 'airframe_id': 'quad_x', 'lidar_serial': 'MID360S_1',
        'c_body_x_m': '0.0', 'c_body_y_m': '0.0', 'c_body_z_m': '-0.05', 'r_body_m': '0.45',
        'extrinsics_sha256': 'bb', 'm15_config_sha256': 'cc',
        'px4_config_sha256': 'dd', 'origin_lat_deg': '21.0', 'origin_alt_m': '15.0',
        'origin_gamma_mps2': '9.786',
    }


def _build_mcap(boot: dict | None, msgs: list[tuple[int, int, bytes]], inc: dict | None = None) -> bytes:
    hdr = _rec(0x01, _s('') + _s('uav_odom'))
    data = bytearray()
    if boot is not None:
        data += _rec(0x0C, _s('uav_odom.boot_header') + _kv(boot))
    if inc is not None:
        data += _rec(0x0C, _s('uav_odom.incident') + _kv(inc))
    data += _rec(0x04, struct.pack('<HH', 1, 0) + _s('/odom/t1') + _s('raw') + _kv({}))
    data += _rec(0x04, struct.pack('<HH', 5, 0) + _s('/odom/ckpt') + _s('raw') + _kv({}))
    for seq, (ch, t_ns, payload) in enumerate(msgs):
        data += _rec(0x05, struct.pack('<HIQQ', ch, seq, t_ns, t_ns) + payload)
    crc = zlib.crc32(MAGIC + hdr + bytes(data)) & 0xFFFFFFFF
    end = _rec(0x0F, struct.pack('<I', crc))
    ftr = _rec(0x02, struct.pack('<QQI', 0, 0, 0))
    return MAGIC + hdr + bytes(data) + end + ftr + MAGIC


class LogAnalyzerTest(unittest.TestCase):
    def test_golden_valid_and_truncated_kill9_mcap(self):
        msgs = [(1, 1_000_000_000, b'ab'), (1, 2_000_000_000, b'cd')]
        raw = _build_mcap(_valid_boot_meta(), msgs)
        with tempfile.TemporaryDirectory() as tmp:
            p = pathlib.Path(tmp) / 'ok.mcap'
            p.write_bytes(raw)
            res = analyze_mcap(p)
            self.assertTrue(res['valid'], res)
            self.assertEqual(res['total_messages'], 2)
            self.assertFalse(res['truncated_unclean_shutdown'])
            self.assertEqual(main(['--input', str(p)]), 0)

            # Truncated mid-footer / pre-kill preserves all complete messages.
            trunc = pathlib.Path(tmp) / 'kill9.mcap'
            trunc.write_bytes(raw[:-25])
            res_k = analyze_mcap(trunc)
            self.assertTrue(res_k['valid'], res_k)
            self.assertTrue(res_k['truncated_unclean_shutdown'])
            self.assertEqual(res_k['total_messages'], 2)

            no_trail = pathlib.Path(tmp) / 'no_trail.mcap'
            no_trail.write_bytes(raw[:-len(MAGIC)])
            res_nt = analyze_mcap(no_trail)
            self.assertTrue(res_nt['valid'], res_nt)
            self.assertTrue(res_nt['truncated_unclean_shutdown'])
            self.assertEqual(res_nt['total_messages'], 2)

    def test_must_fail_corrupted_boot_header_magic_and_crc(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad_magic = pathlib.Path(tmp) / 'bad_magic.mcap'
            bad_magic.write_bytes(b'NOTMCAP!' + b'\x00' * 32)
            self.assertEqual(main(['--input', str(bad_magic)]), 1)

            no_hdr = pathlib.Path(tmp) / 'no_hdr.mcap'
            no_hdr.write_bytes(_build_mcap(None, [(1, 100, b'x')]))
            self.assertFalse(analyze_mcap(no_hdr)['valid'])

            bad_boot = _valid_boot_meta()
            del bad_boot['lidar_serial']
            miss_fld = pathlib.Path(tmp) / 'miss_fld.mcap'
            miss_fld.write_bytes(_build_mcap(bad_boot, [(1, 100, b'x')]))
            self.assertFalse(analyze_mcap(miss_fld)['valid'])

            raw = bytearray(_build_mcap(_valid_boot_meta(), [(1, 100, b'x')]))
            no_end = pathlib.Path(tmp) / 'no_data_end.mcap'
            no_end.write_bytes(bytes(raw[:-50] + raw[-37:]))
            self.assertFalse(analyze_mcap(no_end)['valid'])

            raw[-40] ^= 0xFF
            bad_crc = pathlib.Path(tmp) / 'bad_crc.mcap'
            bad_crc.write_bytes(bytes(raw))
            self.assertFalse(analyze_mcap(bad_crc)['valid'])

            chunk_body = struct.pack('<QQQI', 0, 0, 0, 0) + _s('') + struct.pack('<Q', 0)
            hdr = _rec(0x01, _s('') + _s('uav_odom'))
            data = _rec(0x0C, _s('uav_odom.boot_header') + _kv(_valid_boot_meta())) + _rec(0x06, chunk_body)
            crc = zlib.crc32(MAGIC + hdr + data) & 0xFFFFFFFF
            chunked = pathlib.Path(tmp) / 'chunked.mcap'
            chunked.write_bytes(MAGIC + hdr + data + _rec(0x0F, struct.pack('<I', crc)) + _rec(0x02, struct.pack('<QQI', 0, 0, 0)) + MAGIC)
            res_chk = analyze_mcap(chunked)
            self.assertFalse(res_chk['valid'])
            self.assertTrue(any('Chunk' in err for err in res_chk['errors']))

    def test_incident_window_golden_and_must_fail_out_of_window(self):
        inc = {'reason_code': '7', 'trigger_ns': '25000000000'}
        ok_msgs = [(1, 5_000_000_000, b'a'), (1, 35_000_000_000, b'b')]
        bad_msgs = [(1, 1_000_000_000, b'a'), (1, 35_000_000_000, b'b')]
        with tempfile.TemporaryDirectory() as tmp:
            p_ok = pathlib.Path(tmp) / 'inc_ok.mcap'
            p_ok.write_bytes(_build_mcap(_valid_boot_meta(), ok_msgs, inc=inc))
            self.assertTrue(analyze_mcap(p_ok)['valid'])

            p_bad = pathlib.Path(tmp) / 'inc_bad.mcap'
            p_bad.write_bytes(_build_mcap(_valid_boot_meta(), bad_msgs, inc=inc))
            res_bad = analyze_mcap(p_bad)
            self.assertFalse(res_bad['valid'])

            bad_dirty = _valid_boot_meta()
            bad_dirty['git_dirty'] = 'maybe'
            p_dirty = pathlib.Path(tmp) / 'bad_dirty.mcap'
            p_dirty.write_bytes(_build_mcap(bad_dirty, ok_msgs))
            self.assertFalse(analyze_mcap(p_dirty)['valid'])

            bad_trig = pathlib.Path(tmp) / 'bad_trig.mcap'
            bad_trig.write_bytes(_build_mcap(_valid_boot_meta(), ok_msgs, inc={'reason_code': '7', 'trigger_ns': 'abc'}))
            self.assertFalse(analyze_mcap(bad_trig)['valid'])
            self.assertEqual(len(REQUIRED_BOOT_FIELDS), 16)

    def test_must_fail_body_ball_unset_nonfinite_or_out_of_range(self):
        msgs = [(5, 5_000_000_000, b'c'), (1, 6_000_000_000, b'r')]
        with tempfile.TemporaryDirectory() as tmp:
            for field, value in (('r_body_m', '0.0'), ('r_body_m', '0.1'), ('r_body_m', '100.0'), ('r_body_m', 'nan'),
                                 ('r_body_m', '-1'), ('c_body_x_m', 'inf'), ('c_body_z_m', 'x')):
                boot = _valid_boot_meta()
                boot[field] = value
                path = pathlib.Path(tmp) / f'bad_{field}_{value}.mcap'
                path.write_bytes(_build_mcap(boot, msgs))
                self.assertFalse(analyze_mcap(path)['valid'], f'{field}={value}')
            boot = _valid_boot_meta()
            del boot['r_body_m']
            path = pathlib.Path(tmp) / 'missing.mcap'
            path.write_bytes(_build_mcap(boot, msgs))
            self.assertFalse(analyze_mcap(path)['valid'])

    def test_incident_replay_preamble_golden_and_must_fail(self):
        inc = {'reason_code': '8', 'trigger_ns': '27000000000'}
        good = [(5, 5_000_000_000, b'c'), (1, 5_500_000_000, b'r'),
                (5, 10_000_000_000, b'c'), (1, 37_000_000_000, b'r')]
        early_msg = [(5, 5_000_000_000, b'c'), (1, 4_000_000_000, b'r'), (1, 37_000_000_000, b'r')]
        two_pre = [(5, 0, b'c'), (5, 5_000_000_000, b'c'), (1, 37_000_000_000, b'r')]
        with tempfile.TemporaryDirectory() as tmp:
            p_good = pathlib.Path(tmp) / 'preamble_ok.mcap'
            p_good.write_bytes(_build_mcap(_valid_boot_meta(), good, inc=inc))
            self.assertTrue(analyze_mcap(p_good)['valid'])

            p_early = pathlib.Path(tmp) / 'preamble_early.mcap'
            p_early.write_bytes(_build_mcap(_valid_boot_meta(), early_msg, inc=inc))
            self.assertFalse(analyze_mcap(p_early)['valid'])

            p_two = pathlib.Path(tmp) / 'preamble_two_ckpts.mcap'
            p_two.write_bytes(_build_mcap(_valid_boot_meta(), two_pre, inc=inc))
            self.assertFalse(analyze_mcap(p_two)['valid'])


if __name__ == '__main__':
    unittest.main()
