# ADR-0004: `odom_sim` harness heartbeat and PX4-hang timeouts

- Status: Accepted (owner approved in chat 2026-12-07; values stay TREO)
- Date: 2026-12-07
- Items: `docs/icd/params_m15.yaml` (`harness_heartbeat_timeout`, `px4_hang_timeout`), F15, N7, WP-M0-09 case M3

## Context
The spec requires the harness to mark a run invalid when any stream stops ("heartbeat của mọi
luồng") and to survive a PX4 hang (F15, row "Harness chạy kịch bản"). Neither timeout is in M15, so
the dead-stream case cannot be tested deterministically (issue #32, question Q2).

## Decision
Add two `TREO` parameters, used by the harness only and never by `odom_core`:
- `harness_heartbeat_timeout = 1.0 s`: ten LiDAR scan periods at 10 Hz, measured in sim time while
  the run is `RUNNING`. A stream with no heartbeat for this long makes the run `INVALID`.
- `px4_hang_timeout = 60.0 s`: counted from process start, so the boot wait on the host (built and
  run at `-j2`) is included and one parameter covers both phases. Owner rule: 30.0 s if only
  `RUNNING` were counted, 60.0 s if boot is counted. After it the harness kills the process group
  and marks the run `INVALID`. To be recalibrated from the measured gz and PX4 start-up and
  response times (M0 gate "đo RTF gz").

Both values are development placeholders; results that depend on them are diagnostic.

## Consequences
- `params_generated.hpp` gains two constants. `odom_sim/harness` (child PR A of WP-M0-09) reads them.
- Case M3 (dead stream) and the PX4-hang path become testable with a fault injector that stops one stream.
- Changing a value later is a `TREO` edit and needs no ADR; promoting either to `DUYET` needs one.
