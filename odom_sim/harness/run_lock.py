"""Single-instance run lock for the harness (F15: two overlapping runs corrupt results)."""
import fcntl
import json
import os
import pathlib


class RunLockBusy(RuntimeError):
    """Another harness process holds the lock."""


class RunLock:
    """flock on a file; the kernel drops it when the holder dies, so a crash never wedges it."""

    def __init__(self, path: pathlib.Path | str) -> None:
        self._path = pathlib.Path(path)
        self._fd: int | None = None

    def acquire(self, run_id: str) -> str | None:
        """Take the lock and return the run id of a holder that died without release, else None."""
        self._path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(self._path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            raise RunLockBusy(f'{self._path} is held by another harness process') from None
        try:
            previous = json.loads(os.pread(fd, 4096, 0) or b'{}').get('run_id')
        except ValueError:
            previous = None
        os.ftruncate(fd, 0)
        os.pwrite(fd, json.dumps({'pid': os.getpid(), 'run_id': run_id}).encode(), 0)
        self._fd = fd
        return previous

    def release(self) -> None:
        if self._fd is not None:
            os.ftruncate(self._fd, 0)
            fcntl.flock(self._fd, fcntl.LOCK_UN)
            os.close(self._fd)
            self._fd = None
