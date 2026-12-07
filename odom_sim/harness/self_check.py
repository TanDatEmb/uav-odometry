"""Pre-run self-checks of the harness itself (F15, N7). Each returns a list of problems.

A check run against a deliberately broken harness must return problems; if it returns none, the
check is wrong. The tests run every check against the real harness and against broken variants.
"""
import errno
import json
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
from collections.abc import Callable

from odom_sim.harness.harness import Harness, HarnessRefused, batch_verdict

Make = Callable[..., Harness]
_REPO = pathlib.Path(__file__).resolve().parents[2]


def _fresh_root() -> pathlib.Path:
    return pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_selfcheck_'))


def check_overlap(make: Make) -> list[str]:
    """M1: a second harness on the same lock must refuse and create nothing."""
    root = _fresh_root()
    first, second = make(root), make(root)
    first.start('c0', 1, 0.0)
    problems = []
    try:
        second.start('c0', 2, 0.0)
        problems.append('second harness started while the first was RUNNING')
    except HarnessRefused:
        pass
    if len(list((root / 'runs').iterdir())) != 1:
        problems.append('second harness created a run directory')
    first.finish(True)
    return problems


def _hold_run(root: str) -> None:
    run_dir = Harness(root).start('chold', 0, 0.0)
    print(run_dir, flush=True)
    signal.pause()


def check_crash_restart(make: Make) -> list[str]:
    """M2: after kill -9 in RUNNING the old run turns INVALID, its files stay, the new run is valid."""
    root = _fresh_root()
    child = subprocess.Popen(
        [sys.executable, '-m', 'odom_sim.harness.self_check', '--hold', str(root)],
        stdout=subprocess.PIPE, text=True, cwd=_REPO)
    line = child.stdout.readline().strip() if child.stdout else ''
    if not line:
        child.kill()
        return ['crash helper did not reach RUNNING']
    old_dir = pathlib.Path(line)
    (old_dir / 'artifact.txt').write_text('keep')
    os.kill(child.pid, signal.SIGKILL)
    child.wait()
    child.stdout.close()
    harness = make(root)
    new_dir = harness.start('c1', 1, 0.0)
    problems = []
    if json.loads((old_dir / 'run.json').read_text()).get('state') != 'INVALID':
        problems.append('old run was not marked INVALID')
    if new_dir == old_dir:
        problems.append('new run reused the old run directory')
    if not (old_dir / 'artifact.txt').is_file() or harness.state != 'RUNNING':
        problems.append('old artifacts lost or new run not RUNNING')
    harness.finish(True)
    return problems


def check_dead_stream(make: Make) -> list[str]:
    """M3: one stream stops while another continues; the run must end INVALID, never PASS."""
    harness = make(_fresh_root())
    harness.start('c0', 1, 0.0)
    harness.add_stream('ev', 0.0)
    harness.add_stream('imu', 0.0)
    for step in range(1, 40):
        sim_s = step * 0.1
        harness.heartbeat('imu', sim_s)
        if step < 5:
            harness.heartbeat('ev', sim_s)
        harness.check(sim_s, 0.0)
    verdict = harness.finish(True)
    return [] if verdict == 'INVALID' else [f'run with a dead stream ended {verdict}']


def _full_disk(path: pathlib.Path, obj: dict) -> None:
    raise OSError(errno.ENOSPC, 'No space left on device')


def check_batch_write_error(make: Make) -> list[str]:
    """M5: a result write error inside a batch makes the batch INVALID, not 'n-1 of n pass'."""
    good = make(_fresh_root())
    good.start('c0', 1, 0.0)
    verdicts = [good.finish(True)]
    bad = make(_fresh_root())
    bad.start('c0', 2, 0.0)
    bad._writer = _full_disk
    verdicts.append(bad.finish(True))
    verdict = batch_verdict(verdicts, 2)
    return [] if verdict == 'INVALID' else [f'batch with a failed result write ended {verdict}']


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--hold':
        _hold_run(sys.argv[2])
