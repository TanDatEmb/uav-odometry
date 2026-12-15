"""Gazebo world step for the gate (WP-M0-10): read it, and rewrite it in a copy of a world file."""
import pathlib
import re

_STEP = re.compile(r'(<max_step_size>\s*)([0-9.eE+-]+)(\s*</max_step_size>)')
_RATE = re.compile(r'(<real_time_update_rate>\s*)([0-9.eE+-]+)(\s*</real_time_update_rate>)')


def world_step_s(text: str) -> float:
    """max_step_size of a world; refuses a world without exactly one."""
    found = _STEP.findall(text)
    if len(found) != 1:
        raise ValueError(f'expected one max_step_size, found {len(found)}')
    return float(found[0][1])


def world_with_step(text: str, step_s: float) -> str:
    """Copy of the world text with max_step_size = step_s and the update rate = 1 / step_s."""
    if not step_s > 0.0:
        raise ValueError('step must be positive')
    world_step_s(text)
    if len(_RATE.findall(text)) != 1:
        raise ValueError('expected one real_time_update_rate')
    text = _STEP.sub(lambda m: f'{m.group(1)}{step_s:g}{m.group(3)}', text)
    return _RATE.sub(lambda m: f'{m.group(1)}{1.0 / step_s:g}{m.group(3)}', text)


def write_gate_world(src: pathlib.Path, wd: pathlib.Path, step_s: float) -> pathlib.Path:
    """Write <wd>/worlds/default.sdf as a copy of `src` with the gate step; `src` stays untouched."""
    worlds = wd / 'worlds'
    worlds.mkdir()
    (worlds / 'default.sdf').write_text(world_with_step(src.read_text(), step_s))
    return worlds
