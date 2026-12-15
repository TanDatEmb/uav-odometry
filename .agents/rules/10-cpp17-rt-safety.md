# 10 — C++17 and real-time safety

## Build
- `odom_core` builds with `-fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wshadow
  -Wconversion -Werror`. Third-party headers (Eigen, SDK2, MCAP, OctVox) are included as system
  headers. A third-party library that needs exceptions or RTTI stays behind a wrapper target built
  with its own flags; its exceptions never cross into `odom_core`.
- No `assert()` or `abort()` in Release builds.

## Errors
- Every function that can fail returns `[[nodiscard]] ErrorCode` or
  `[[nodiscard]] Result<T, ErrorCode>`. Code ranges: `0x01xx` input, `0x02xx` math/filter,
  `0x03xx` concurrency/resource, `0x04xx` config/storage.
- Severity: PRE_ARM_BLOCK (arming check fails), DIAG (counter + log only), DEGRADED (isolate the
  source, EV continues), CRITICAL (drop the step, never publish NaN). The EV behaviour on FAIL is
  defined only by M1–M16; do not invent it.
- Boundaries check every input: finite, in range, monotonic time. Inside the core, after each
  update: symmetrise P, check the diagonal is positive, clamp the arguments of `acos`, `sqrt` and
  denominators. An internal NaN rolls the step back and raises CRITICAL.

## Hot paths (T1 filter, T2 LiDAR)
- [CRITICAL] No heap allocation, no mutex, condition variable or `shared_ptr` handoff, no disk or
  console I/O, no string formatting, no ROS API call. Data leaves T1 and T2 only through static
  SPSC rings (`alignas(64)` head and tail, release/acquire, power-of-two capacity). EV is published
  by the ROS I/O thread, never by T1.
- Allowed synchronisation: SPSC ring, SeqLock (one writer, many readers), plain `std::atomic`.
- Single writer per object: T1 owns the filter state, OOSM buffer, frame tracker and the
  prior table by `scan_id`; T2 owns the local map, candidate buffer and quality ladder.
- The watchdog runs on its own monotonic timer, on a core different from T1 (or at higher
  priority), so it still runs when T1 hangs.
- Parameters and extrinsics (body ball included) are immutable after initialisation.
- Map coordinates are `double` or block-local (double block origin, float offset).

## Size limits (CI enforced)
| Item | Limit |
|---|---|
| Line | 100 characters |
| Identifier | 36 characters (12–28 recommended) |
| Function | 60 logic lines |
| Nesting | 3 levels, prefer early return |
| Parameters | 5 (more: an `Input` struct) |
| File | 400 lines (generated files excluded) |
| PR | 500 new code lines (tests and docs excluded) |

## Tests
- Jacobians: finite difference error at most 1e-6. Covariance transforms: invariants at most 1e-9.
- Hot paths: allocation-trap test. Queues: 60 s TSan stress at 10× rate.
- Every tool and gate has a must-fail case that must report FAIL.
