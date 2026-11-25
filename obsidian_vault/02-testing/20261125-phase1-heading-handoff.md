# Phase 1 implementation and field handoff — November 25, 2026

**DRAFT - UNTESTED IN THE FIELD. Software work executed; assisted Auto held.**

## Agreed direction

Al completed condition-sheet review and requested deletion of rows 17-22.
The canonical review copy is `20261125-error-condition-tracking.xlsx` in this
folder. Existing proposal age/sequence/range protection remains in code even
though its separate spreadsheet row was removed. Assisted position or heading
commands **0.5 m/s**, with a **10-second time-only allowance** from loss. This
supersedes 3 m/30 s/0.3 m/s. No distance budget, and no local lease extension.

One position service owns GPS/IMU/encoders/RTCM. `position_model.py` is its
internal calculation module, not another process. The safety supervisor runs
inside the existing Teensy bridge. Condition rows name their actual check owner,
recipient/action and implementation status without listing the whole pipeline.

## Implemented Phase 1

- `position_model.py`: named baseline bounds, comprehensive heading quality,
  explicit Fixed-position/confirmed-or-assisted-heading navigation statement,
  loss timing and support. Uses calibrated continuous gyro prediction between
  the established five-second GNSS corrections. Position assistance is excluded.
- `calc_publish_position.py`: opt-in atomic RAM navigation publication, raw GNSS
  unchanged, navigation included with recorder pose records; optional software
  heading mask; IMU failure leaves healthy GNSS acquisition alive.
- `rpi_arbitrator_inputs_20261031.py`: when explicitly enabled, read same-boot
  pose directly rather than interpreting controller-reported raw heading again.
- `rpi_safety_supervisor_20261031.py`: Fixed position required, 10-second assisted
  expiry, 0.5 m/s output, existing latch/reset/Manual/E-stop protections retained.
- `pure_pursuit_controller_20261022.py`: opt-in supported-pose input, uses producer
  support rather than a second raw-GNSS heading-quality decision, and proposes
  0.5 m/s during assistance. Proposal/health feed remains unchanged in ownership.

Interface: `/run/tractor-position/navigation.json`, atomically replaced at 20 Hz,
schema 1, boot identity, sequence, monotonic time, lat/lon/heading, source flags,
loss time/elapsed and support/reason. Readers reject other boots, malformed or
nonfinite data and age >250 ms. No new UDP port or daemon. Four raw GNSS copies
and recorder's sole ownership of UDP 6009 are unchanged. Shadow `valid_for_control`
remains false; the opt-in contract is separate. Current service files do not
enable it automatically. No firmware change or Tractor01 deployment performed.

Five seconds of confirmed heading clears an unexpired producer incident; brief
recoveries do not reset it. At elapsed >=10 s, supervisor Pause latches and needs
the existing stopped, fresh operator-Pause acknowledgement. A producer restart
cannot silently recalibrate a moving tractor. Healthy GNSS may still support
heading with stale IMU, but IMU-assisted heading cannot.

## Verification and accuracy hold

81 targeted tests pass, including existing consolidated startup and supervisor,
collector, production bridge, wire/producer and fault-simulation regressions.
Tests cover timer boundary, speed, immediate RTK loss, IMU gaps, missing/stale/
other-boot pose, recovery, latch, Manual and E-stop priority, and shared consumer
input. They do not validate actuator stopping distance or real heading accuracy.

The existing November 19 raw capture was replayed using corrected gyro and
10-second masks, preserving healthy GNSS as comparison truth. Sessions are not
bridged; windows with gaps or unhealthy comparison data are rejected. The
report retains 58 complete windows; median per-window maximum disagreement is
about 1.1 degrees, worst **19.43 degrees**. This does not identify the root cause
or prove GNSS is surveyed truth. No new gyro calibration was fitted to hide it.
The Auto launcher is held for accuracy review. An observation-only Manual field
mission is provided first, with 6 s masks while moving and a parked 12 s expiry
status check. A manual mission cannot validate actual Auto stopping behavior.

Field package:
`field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261125_PHASE1_HEADING_DRAFT_UNTESTED/README.md`.
It includes a ~30 m existing-route prefix, source/route hashes, replay report,
temporary activation, current preflight and rollback. No private logger is used.
Read the package before Saturday November 28. Git pull alone enables no test.

## Reproduce desktop checks

```text
python -m unittest tractor_rpi.testing.test_phase1_heading_20261125 tractor_rpi.testing.test_consolidated_startup tractor_rpi.testing.test_rpi_safety_supervisor_20261031 tractor_rpi.testing.test_rpi_arbitrator_inputs_20261031 tractor_rpi.testing.test_rpi_arbitrator_production_bridge_20261104 tractor_rpi.testing.test_rpi_arbitrator_wire_20261031 tractor_rpi.testing.test_rpi_arbitrator_producers_20261031 tractor_rpi.testing.test_rpi_full_arbitrator_fault_simulation_20261031
python -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify
python -m tractor_rpi.tools.phase1_heading.replay_20261125 field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261119_manual --output outputs/phase1-replay/report.json
```

## Continuation prompt: finish Phase 1 field validation

Read AGENTS.md, current field context, this handoff, the condition sheet and the
Phase 1 package README. Keep the 0.5 m/s, 10-second time-only policy and existing
leases. First investigate the recorded heading outliers using exact session and
sample timing, turn rate, GNSS flags and IMU mounting evidence; do not assume a
cause or arbitrarily tune gyro scale. Review the new Manual observation run and
agree measurable heading/CTE tolerances. Maintain the Auto hold until the result
supports a separate reviewed release. Then validate confirmed-GNSS tracking,
6-second heading assistance, real Pause at 10 seconds, immediate RTK-loss Pause,
recovery and operator controls on the short blades-off route. Preserve raw data,
hashes and source commit; update validation state from evidence only. Do not
implement Phase 2 or change Teensy firmware in this task.
