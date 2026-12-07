"""Pre-run checks for the harness: no stale simulator process, parameters read back (F15)."""
import pathlib
from collections.abc import Callable, Mapping

STALE_NAMES = ('px4', 'gz', 'gzserver', 'gzclient', 'ruby')


def stale_process_check(
    names: tuple[str, ...] = STALE_NAMES, proc_root: pathlib.Path | str = '/proc',
) -> Callable[[], str | None]:
    """Return a check that fails while a process with one of these names exists."""
    def check() -> str | None:
        found = []
        for comm in pathlib.Path(proc_root).glob('[0-9]*/comm'):
            try:
                name = comm.read_text().strip()
            except OSError:
                continue  # the process ended while scanning
            if name in names:
                found.append(f'{name}({comm.parent.name})')
        return f'stale processes: {", ".join(sorted(found))}' if found else None
    return check


def param_readback_check(
    expected: Mapping[str, float], read: Callable[[str], float | None],
) -> Callable[[], str | None]:
    """Return a check that fails if any parameter reads back different or is unreadable."""
    def check() -> str | None:
        bad = [f'{k}: want {v}, got {read(k)}' for k, v in expected.items() if read(k) != v]
        return f'parameter readback mismatch: {"; ".join(bad)}' if bad else None
    return check
