# Phase 2 continuation prompt — November 25, 2026

Pending Phase 1 field validation; no encoder-supported control implemented yet.

Read AGENTS.md, the November 25 condition sheet and Phase 1 handoff/field results,
plus `20261120-two-square-encoder-calibration.md`. Keep the single position-service
architecture and retain validated IMU heading functionality. Do not repeat the
completed encoder fit: left 11324.463159335863 ticks/m, right
11303.42226070444 ticks/m; preserve 16384 physical ticks/revolution and existing
forward signs. These empirical values are not yet installed/commissioned.

Implement encoder-assisted position from the last confirmed RTK Fixed position,
using valid continuous wheel increments and supported heading. Report confirmed/
assisted/unavailable support and transition time explicitly. A stale held
coordinate is not a supported estimate. The supervisor owns motion permission.
Apply **0.5 m/s** and a **10-second time-only limit**; no distance budget and no
extension of freshness/command leases. If heading and position both degrade,
use the earliest still-active loss time, not a new budget for each sensor.
Specify recovery/rearm behavior consistently with Phase 1 before implementation.

Begin with recorded-data loss masks retaining raw GNSS for error comparison.
Cover straight travel, turns, reverse observations, wheel sign/scale, gaps,
encoder resets, IMU loss, simultaneous losses, source restarts and RTK recovery.
Keep four raw GNSS feeds unchanged. Preserve hashes, timing, session identity,
configuration and outputs. Require measurable replay accuracy, software boundary
tests and a reviewed short blades-off field package before enabling control.
Do not change Teensy firmware, service ownership or blade authority.
