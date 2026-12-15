"""Gazebo world step for the gate (WP-M0-10): read it, and rewrite it in a copy of a world file."""
import math
import pathlib
import re

_STEP = re.compile(r'(<max_step_size>\s*)([0-9.eE+-]+)(\s*</max_step_size>)')
_COMMENT = re.compile(r'<!--.*?-->', re.DOTALL)
_RATE = re.compile(r'(<real_time_update_rate>\s*)([0-9.eE+-]+)(\s*</real_time_update_rate>)')


def world_step_s(text: str) -> float:
    """max_step_size of a world; refuses a world without exactly one."""
    found = _STEP.findall(_COMMENT.sub('', text))
    if len(found) != 1:
        raise ValueError(f'expected one max_step_size, found {len(found)}')
    return float(found[0][1])


def world_with_step(text: str, step_s: float) -> str:
    """Copy of the world text with max_step_size = step_s and the update rate = 1 / step_s."""
    if not (math.isfinite(step_s) and step_s > 0.0):
        raise ValueError('step must be finite and positive')
    world_step_s(text)
    if len(_STEP.findall(text)) != 1 or len(_RATE.findall(text)) != 1:
        raise ValueError('expected one live max_step_size and one real_time_update_rate, no comments')
    text = _STEP.sub(lambda m: f'{m.group(1)}{step_s:g}{m.group(3)}', text)
    return _RATE.sub(lambda m: f'{m.group(1)}{1.0 / step_s:g}{m.group(3)}', text)


def write_gate_world(src: pathlib.Path, wd: pathlib.Path, step_s: float) -> pathlib.Path:
    """Write <wd>/worlds/default.sdf as a copy of `src` with the gate step; `src` stays untouched."""
    worlds = wd / 'worlds'
    worlds.mkdir(exist_ok=True)
    (worlds / 'default.sdf').write_text(world_with_step(src.read_text(), step_s))
    return worlds


def observed_step_ns(stamp_gaps_ns: list[int]) -> int:
    """Largest step that divides every gap between stamps of one run; 0 if there is no gap.

    Gazebo publishes only on world steps, so every gap is a whole number of steps. At 4 ms the pose
    gaps were 20 ms and at 1 ms they were 17 ms (60 Hz rounded up to a step): the divisor shows
    which world Gazebo really loaded, and not which file the gate wrote.
    """
    out = 0
    for gap in stamp_gaps_ns:
        out = math.gcd(out, abs(int(gap)))
    return out
