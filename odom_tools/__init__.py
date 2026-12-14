"""Offline verification, calibration and diagnostic tools for uav-odometry (N7)."""
import functools
import pathlib

import yaml

DEFAULT_M15_PATH = pathlib.Path(__file__).resolve().parents[1] / 'docs/icd/params_m15.yaml'


@functools.lru_cache(maxsize=8)
def _parse_yaml(text: str):
    return yaml.safe_load(text)  # keyed by content: an edited file is parsed again


def load_m15_params(path: pathlib.Path | str | None = None) -> dict:
    """Load M15 parameters keyed by name from docs/icd/params_m15.yaml."""
    target = DEFAULT_M15_PATH if path is None else pathlib.Path(path)
    doc = _parse_yaml(target.read_text()) or {}
    params = doc.get('params')
    if not isinstance(params, list):
        raise ValueError(f'{target}: missing params list')
    return {p['name']: p for p in params if isinstance(p, dict) and 'name' in p}


def require_m15_param(name: str, path: pathlib.Path | str | None = None) -> tuple[float, str]:
    """Return (float_value, status) for an M15 parameter, failing closed if unset."""
    entry = load_m15_params(path).get(name)
    if entry is None or entry.get('value') is None:
        raise ValueError(f'M15 parameter {name!r} missing or unset')
    return float(entry['value']), str(entry['status'])
