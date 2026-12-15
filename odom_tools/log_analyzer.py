"""MCAP v0 validator, Boot Header guard, incident checker & 1-page report generator (M16, F16)."""
import argparse, json, math, pathlib, struct, sys, zlib
from odom_tools import require_m15_param

MAGIC = b'\x89MCAP0\r\n'
REQUIRED_BOOT_FIELDS = (
    'git_commit', 'git_dirty', 'build_flags', 'cpu_arch', 'airframe_id', 'lidar_serial',
    'c_body_x_m', 'c_body_y_m', 'c_body_z_m', 'r_body_m',
    'extrinsics_sha256', 'm15_config_sha256', 'px4_config_sha256',
    'origin_lat_deg', 'origin_alt_m', 'origin_gamma_mps2',
)

def _read_str(buf: bytes, pos: int) -> tuple[str, int]:
    if pos + 4 > len(buf):
        raise ValueError('truncated string header')
    n = struct.unpack_from('<I', buf, pos)[0]
    if pos + 4 + n > len(buf):
        raise ValueError('truncated string body')
    return buf[pos + 4:pos + 4 + n].decode('utf-8', errors='replace'), pos + 4 + n

def _read_map(buf: bytes, pos: int) -> tuple[dict[str, str], int]:
    if pos + 4 > len(buf):
        raise ValueError('truncated map header')
    mlen = struct.unpack_from('<I', buf, pos)[0]
    end = pos + 4 + mlen
    if end > len(buf):
        raise ValueError('truncated map body')
    cur, out = pos + 4, {}
    while cur < end:
        k, cur = _read_str(buf, cur)
        v, cur = _read_str(buf, cur)
        out[k] = v
    if cur != end:
        raise ValueError('map length mismatch')
    return out, end

def _validate_boot_header(boot: dict[str, str] | None, errors: list[str],
                          params_path: pathlib.Path | str | None = None) -> None:
    if boot is None:
        errors.append('missing uav_odom.boot_header metadata record')
        return
    missing = [f for f in REQUIRED_BOOT_FIELDS if f not in boot or not str(boot[f]).strip()]
    if missing:
        errors.append(f'incomplete boot_header fields: {missing}')
        return
    if boot['git_dirty'] not in ('true', 'false'):
        errors.append(f"invalid git_dirty flag: {boot['git_dirty']!r}")
    try:
        lat, alt, gamma = float(boot['origin_lat_deg']), float(boot['origin_alt_m']), float(boot['origin_gamma_mps2'])
        if not (math.isfinite(lat) and math.isfinite(alt) and math.isfinite(gamma) and gamma > 0.0):
            errors.append('invalid non-finite or non-positive origin in boot_header')
    except ValueError:
        errors.append('non-numeric origin fields in boot_header')
    _validate_body_ball(boot, errors, params_path)


def _validate_body_ball(boot: dict[str, str], errors: list[str],
                        params_path: pathlib.Path | str | None = None) -> None:
    """ADR-0007: c_body finite, r_body inside (r_min, r_max) of M15; no default."""
    r_min, r_max = require_m15_param('r_min', params_path)[0], require_m15_param('r_max', params_path)[0]
    try:
        centre = [float(boot[k]) for k in ('c_body_x_m', 'c_body_y_m', 'c_body_z_m')]
        radius = float(boot['r_body_m'])
    except (KeyError, ValueError):
        errors.append('non-numeric body ball fields in boot_header')
        return
    if not (all(math.isfinite(v) for v in centre) and math.isfinite(radius)):
        errors.append('non-finite body ball in boot_header')
    elif not (r_min < radius < r_max):
        errors.append(f'r_body_m {radius} outside ({r_min}, {r_max}) in boot_header')

def analyze_mcap(path: pathlib.Path | str, params_path: pathlib.Path | str | None = None) -> dict:
    """Parse an MCAP v0 file sequentially, validating Boot Header, CRC32, and incident window."""
    raw = pathlib.Path(path).read_bytes()
    errors: list[str] = []
    if len(raw) < len(MAGIC) or raw[:len(MAGIC)] != MAGIC:
        return {'valid': False, 'errors': ['missing or invalid leading MCAP0 magic'], 'total_messages': 0}

    pos, saw_header, saw_footer, saw_trailing_magic, truncated = len(MAGIC), False, False, False, False
    data_end, crc_expected = None, None
    boot_hdr, inc_meta = None, None
    channels, msg_counts = {}, {}
    t_min, t_max, total_msgs, ckpt_t = None, None, 0, []

    while pos < len(raw):
        if raw[pos:pos + len(MAGIC)] == MAGIC and pos + len(MAGIC) == len(raw):
            saw_trailing_magic = True
            pos += len(MAGIC)
            break
        if pos + 9 > len(raw):
            truncated = True
            break
        op, rlen = struct.unpack_from('<BQ', raw, pos)
        if pos + 9 + rlen > len(raw):
            truncated = True
            break
        rec_start, body = pos, raw[pos + 9:pos + 9 + rlen]
        pos += 9 + rlen
        try:
            if op == 0x01:
                _, h_cur = _read_str(body, 0)
                _, h_end = _read_str(body, h_cur)
                if h_end != len(body):
                    raise ValueError('header length mismatch')
                saw_header = True
            elif op == 0x02:
                saw_footer = True
            elif op == 0x04:
                cid, _ = struct.unpack_from('<HH', body, 0)
                topic, _ = _read_str(body, 4)
                channels[cid] = topic
                msg_counts.setdefault(topic, 0)
            elif op == 0x05:
                cid, _, log_t, _ = struct.unpack_from('<HIQQ', body, 0)
                topic = channels.get(cid, f'ch_{cid}')
                if topic == '/odom/ckpt': ckpt_t.append(log_t)
                msg_counts[topic] = msg_counts.get(topic, 0) + 1
                total_msgs += 1
                t_min = log_t if t_min is None else min(t_min, log_t)
                t_max = log_t if t_max is None else max(t_max, log_t)
            elif op == 0x06:
                errors.append('unsupported MCAP Chunk record (op=0x06)')
            elif op == 0x0F:
                data_end, crc_expected = rec_start, struct.unpack_from('<I', body, 0)[0]
            elif op == 0x0C:
                name, cur = _read_str(body, 0)
                meta, _ = _read_map(body, cur)
                if name == 'uav_odom.boot_header':
                    boot_hdr = meta
                elif name == 'uav_odom.incident':
                    inc_meta = meta
        except (struct.error, ValueError) as exc:
            errors.append(f'corrupt record op=0x{op:02x}: {exc}')
            break

    if not saw_header:
        errors.append('missing MCAP Header record')
    if not (saw_footer and saw_trailing_magic):
        truncated = True
    _validate_boot_header(boot_hdr, errors, params_path)
    if (saw_footer or saw_trailing_magic) and data_end is None:
        errors.append('missing MCAP DataEnd record in closed segment')
    elif data_end is not None and crc_expected is not None and crc_expected != 0:
        actual_crc = zlib.crc32(raw[:data_end]) & 0xFFFFFFFF
        if actual_crc != crc_expected:
            errors.append(f'DataEnd CRC32 mismatch: expected=0x{crc_expected:08x}, actual=0x{actual_crc:08x}')
    if inc_meta is not None:
        try:
            trig = int(inc_meta['trigger_ns'])
        except (KeyError, ValueError):
            errors.append('missing or non-numeric trigger_ns in incident metadata')
            trig = -1
        if trig >= 0 and t_min is not None and t_max is not None:
            w_before = int(round(require_m15_param('tier2_window_before', params_path)[0] * 1.0e9))
            w_after = int(round(require_m15_param('tier2_window_after', params_path)[0] * 1.0e9))
            pre = [t for t in ckpt_t if t < trig - w_before]
            if len(pre) > 1 or t_min < (pre[0] if pre else trig - w_before) or t_max > trig + w_after:
                errors.append(f'incident timestamps [{t_min}, {t_max}] outside [{pre[0] if pre else trig - w_before}, {trig + w_after}]')
        elif trig < 0 and not any('trigger_ns' in err for err in errors):
            errors.append('negative trigger_ns in incident metadata')

    return {
        'valid': len(errors) == 0, 'errors': errors, 'boot_header': boot_hdr, 'channels': channels,
        'message_counts': msg_counts, 'total_messages': total_msgs, 't_min_ns': t_min, 't_max_ns': t_max,
        'truncated_unclean_shutdown': truncated, 'incident': inc_meta,
    }

def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input', required=True, type=pathlib.Path)
    out = analyze_mcap(ap.parse_args(argv).input)
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0 if out['valid'] else 1

if __name__ == '__main__':
    sys.exit(main())
