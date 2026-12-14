"""Run state machine, heartbeat supervision and verdict of the scenario harness (F15, N7).

States: IDLE -> LOCKED -> PRECHECK -> RUNNING -> DRAINING -> VERDICT -> UNLOCKED, and INVALID from
any state. An INVALID run never maps to PASS. Stream heartbeats are judged in sim time;
the PX4 hang timeout is wall time counted from process start (ADR-0004).
"""
import json
import os
import pathlib
import platform
import sys
import time
from collections.abc import Callable, Iterable

import numpy

from odom_sim.harness.run_lock import RunLock, RunLockBusy
from odom_tools import require_m15_param

_NEXT = {
    'IDLE': ('LOCKED',), 'LOCKED': ('PRECHECK',), 'PRECHECK': ('RUNNING',),
    'RUNNING': ('DRAINING',), 'DRAINING': ('VERDICT',), 'VERDICT': ('UNLOCKED',),
}
_OPEN_STATES = ('LOCKED', 'PRECHECK', 'RUNNING', 'DRAINING', 'VERDICT')  # every state before UNLOCKED


class HarnessRefused(RuntimeError):
    """The run did not start; nothing was run."""


def write_json(path: pathlib.Path, obj: dict) -> None:
    """Atomic, durable write: a crash leaves the old content or the new one, never half."""
    tmp = path.with_suffix(path.suffix + '.tmp')
    with open(tmp, 'w') as handle:
        json.dump(obj, handle, sort_keys=True)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


class Harness:
    def __init__(
        self, root: pathlib.Path | str, *, params_path: pathlib.Path | str | None = None,
        prechecks: Iterable[Callable[[], str | None]] = (), lock_factory=RunLock, writer=write_json,
    ) -> None:
        self.root = pathlib.Path(root)
        self._lock = lock_factory(self.root / 'harness.lock')
        self._writer = writer
        self._prechecks = tuple(prechecks)
        self._hb_timeout_s, hb_status = require_m15_param('harness_heartbeat_timeout', params_path)
        self._px4_timeout_s, px4_status = require_m15_param('px4_hang_timeout', params_path)
        # A TREO threshold makes every verdict diagnostic, not acceptance evidence (AGENTS.md).
        self.diagnostic = 'DUYET' != hb_status or 'DUYET' != px4_status
        self.state = 'IDLE'
        self.reason: str | None = None
        self.run_dir: pathlib.Path | None = None
        self._meta: dict = {}
        self._streams: dict[str, float] = {}
        self._px4_last_s = 0.0

    def _new_run_dir(self, run_id: str) -> pathlib.Path:
        run_dir = self.root / 'runs' / run_id
        run_dir.mkdir(parents=True, exist_ok=False)  # a run never writes into an old directory
        return run_dir

    def _goto(self, state: str) -> None:
        assert state in _NEXT[self.state], f'illegal transition {self.state} -> {state}'
        self.state = state
        self._save()

    def _save(self) -> None:
        if self.run_dir is not None:
            self._writer(
                self.run_dir / 'run.json',
                {**self._meta, 'state': self.state, 'reason': self.reason})

    def _recover_unfinished(self) -> None:
        """Holding the lock means every run still open on disk belongs to a dead harness."""
        for run_file in sorted((self.root / 'runs').glob('*/run.json')):
            old = json.loads(run_file.read_text())
            if old.get('state') in _OPEN_STATES:
                old.update(state='INVALID', reason='harness_died_while_' + old['state'])
                if 'verdict' in old:
                    old['verdict'] = 'INVALID'  # the returned verdict was INVALID, keep the record equal
                self._writer(run_file, old)

    def start(
        self, commit: str, seed: int, wall_s: float, versions: dict | None = None,
        streams: Iterable[str] = (), sim_s: float = 0.0,
    ) -> pathlib.Path:
        run_id = f'{commit}_s{seed}_{time.time_ns()}'
        versions = {'python': platform.python_version(), 'numpy': numpy.__version__, **(versions or {})}
        print(f'harness: commit={commit} seed={seed} versions={versions}', file=sys.stderr)
        try:
            self._lock.acquire(run_id)
        except RunLockBusy as err:
            raise HarnessRefused(str(err)) from err
        self.state, self.reason, self.run_dir, self._meta = 'LOCKED', None, None, {}
        self._streams = {name: sim_s for name in streams}  # nothing carries over from a past run
        try:
            self._recover_unfinished()
            self.run_dir = self._new_run_dir(run_id)
            self._meta = {
                'run_id': run_id, 'commit': commit, 'seed': seed, 'versions': versions,
                'diagnostic': self.diagnostic}
            self._goto('PRECHECK')
            for check in self._prechecks:
                error = check()
                if error:
                    raise HarnessRefused(error)
            self._px4_last_s = wall_s
            self._goto('RUNNING')
        except Exception as err:  # any startup fault: release the lock, never run on bad state
            self.invalidate(f'start failed: {err}')
            if isinstance(err, HarnessRefused):
                raise
            raise HarnessRefused(str(err)) from err
        return self.run_dir

    def add_stream(self, name: str, sim_s: float) -> None:
        self._streams[name] = sim_s

    def heartbeat(self, name: str, sim_s: float) -> None:
        self._streams[name] = sim_s

    def px4_response(self, wall_s: float) -> None:
        self._px4_last_s = wall_s

    def check(self, sim_s: float, wall_s: float) -> bool:
        """Return False and invalidate the run when a stream or PX4 has gone silent."""
        if self.state != 'RUNNING':
            return self.state != 'INVALID'
        for name, last in self._streams.items():
            if sim_s - last > self._hb_timeout_s:
                self.invalidate(f'stream {name} silent {sim_s - last:.3f} s')
                return False
        if wall_s - self._px4_last_s > self._px4_timeout_s:
            self.invalidate(f'px4 silent {wall_s - self._px4_last_s:.1f} s')
            return False
        return True

    def invalidate(self, reason: str) -> None:
        if self.state == 'INVALID':
            return
        self.state, self.reason = 'INVALID', reason
        if 'verdict' in self._meta:
            self._meta['verdict'] = 'INVALID'  # record and returned verdict must agree
        try:
            self._save()
        except OSError:
            pass  # the run is already invalid; the lock must still be released
        self._release()

    def _release(self) -> None:
        try:
            self._lock.release()
        except OSError:
            pass  # the lock is dropped anyway; the verdict must still be returned

    def finish(self, passed: bool) -> str:
        """Return PASS, FAIL (with _DIAGNOSTIC while a threshold is TREO) or INVALID. Any write error or earlier fault gives INVALID."""
        if self.state != 'RUNNING':
            self.invalidate(f'finish called in state {self.state}')
            return 'INVALID'
        verdict = ('PASS' if passed else 'FAIL') + ('_DIAGNOSTIC' if self.diagnostic else '')
        try:
            self._goto('DRAINING')
            self._meta['verdict'] = verdict
            self._goto('VERDICT')
            self._goto('UNLOCKED')
        except OSError as err:
            self.invalidate(f'result write failed: {err}')
            return 'INVALID'
        self._release()
        return verdict


def batch_verdict(verdicts: list[str], expected: int) -> str:
    """A batch passes only if every expected run ran, was valid and passed; diagnostic stays so."""
    if len(verdicts) != expected or 'INVALID' in verdicts:
        return 'INVALID'
    tag = '_DIAGNOSTIC' if any(v.endswith('_DIAGNOSTIC') for v in verdicts) else ''
    return ('PASS' if all(v.startswith('PASS') for v in verdicts) else 'FAIL') + tag
