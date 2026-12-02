# Assisted position implementation review — December 1, 2026

DRAFT — NOT FIELD VALIDATED. No Tractor01 change was made during home development.

Al approved extending IMU-heading assistance to encoder-assisted position for the
next supervised repeat of the same boundary: shared 5 seconds and 0.5 m/s cap.
Reviewed ticks/metre values were reused without fitting or recalibration.

## What the replay checks

The actual production PoseModel is fed reconstructed GNSS events, recorded
bias-corrected gyro samples and signed encoder rows. After seven seconds of
warm-up, RTK position is withheld from the estimator for 4.9 seconds, every ten
seconds between 14:33:30 and 14:39:08 Eastern. The retained raw Fixed positions
are used only as comparison data, never as corrections inside a mask.

34 candidate windows; 29 have healthy Fixed reference and heading throughout.
The other five are excluded from accuracy scoring, not counted as successes.
All eligible mask samples remained supported.

| Endpoint disagreement against recorded Fixed position | Result |
|---|---:|
| Median | 0.094 m |
| P95 | 0.222 m |
| Maximum | 0.235 m |

Position is compared at the common wheel sample time, not extrapolated to the
display time. These are overlapping-context software experiments, not independent
field trials or proof of actual AUTO control accuracy. Raw 20 Hz GNSS snapshots
reconstruct source arrivals; the shared timestamp prevents exact independent GGA
timing. Recorded Fixed position is accepted reference, not surveyed truth.
GNSS antenna lever arm, wheel slip, tire changes and host timing remain limitations.
Calibration remains left11324.463159335863/right11303.42226070444 ticks/m.

All eight closed daily segment manifests verified before replay. Exact windows,
exclusions, source manifest hashes and calibration digest are in position_masks.json.
Raw data were not modified. The full-day archive provenance remains documented
in the adjacent 20261201_imu_boundary_auto analysis.

## Implementation and ownership

- calc_publish_position.py: existing acquisition threads/main loop and navigation file.
- position_model.py: internal calculation module, aligned cumulative wheel totals,
  Fixed anchor and signed distance integration with source-aligned heading.
- rpi_safety_supervisor_20261031.py inside existing bridge: independently enforce
  shared allowance, statement age and speed cap; preserve existing latch/acknowledgement.
- Existing Pure Pursuit: consume one producer position/heading and calculate steering/CTE.
- Existing phone: present bridge advisory; never infer motion permission from its text.
- Recorder: raw GNSS plus wheel/IMU/navigation/actual-output evidence remain captured.

No added process, raw UDP schema change, geometry widening, firmware update or EKF.
Heading-only/default behavior remains separate from explicit assisted-position activation.

## Software validation and next field run

129 targeted tests passed for pose/heading, loss order and budget, signed travel,
asynchronous wheels, missing scale, gap/error recovery, common-wheel age, freshness,
speed caps/zero, supervisor latch/leases, parser/display guidance, activation and
dashboard integration. This does not constitute hardware/browser field validation.

The field README is:
../../mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/README.md

Use its existing field-tool commands with --boundary-auto --position-assisted.
Require both sources confirmed, calibrated IMU, both wheels and Assisted position
readiness before starting. Follow the established engine/dashboard/voice/Manual
to start/PAUSE/disengage/Start Mission/PASS/engage/AUTO sequence.

Five seconds will not bridge the prolonged December 1 outage. Expected behavior
there is assistance followed by a latched stop, then healthy/stable recovery and
route reacquisition. Manual relocation can still put the tractor beyond the
original two-metre forward window. Advisory distance/bearing/facing heading helps
Manual repositioning but does not command it or establish a clear intervening path.
