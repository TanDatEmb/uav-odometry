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

    def acquire(self, run_id: str) -> None:
        """Take the lock and record the holder. On any failure the descriptor is closed (unlocked)."""
        self._path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(self._path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            raise RunLockBusy(f'{self._path} is held by another harness process') from None
        try:
            os.ftruncate(fd, 0)
            os.pwrite(fd, json.dumps({'pid': os.getpid(), 'run_id': run_id}).encode(), 0)
        except OSError:
            os.close(fd)  # closing drops the flock; release() could not reach this fd
            raise
        self._fd = fd

    def release(self) -> None:
        """Drop the lock even if clearing the record fails (closing the descriptor unlocks it)."""
        if self._fd is not None:
            fd, self._fd = self._fd, None
            try:
                os.ftruncate(fd, 0)
            finally:
                os.close(fd)
