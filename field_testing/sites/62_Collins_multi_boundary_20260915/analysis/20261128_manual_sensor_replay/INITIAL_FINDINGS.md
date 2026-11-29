# November 28, 2026 initial manual-run findings

Downloaded 48,995,675-byte archive and all four sealed manifests verified on Windows.
Raw files are preserved under the ignored runs/ evidence directory; no robot settings were changed by this analysis.
Operator reports two manual squares, approximately 13:25–13:40 EST. Replay includes context from 13:24 through 13:42:30.

## Parked heading mask

Recorded navigation became heading-assisted at 13:40:08.932 EST.
It became unsupported at 13:40:18.982, with assisted elapsed time 10.049611 s.
Confirmed GNSS heading and supported status returned at 13:40:20.932.
This establishes the producer's observed expiry at the first recorded statement after 10 s.
It does not establish a moving safety-supervisor stop or latched stop acknowledgement.
Raw GNSS continued to be recorded during the mask.

## Offline heading prediction

The existing Phase 1 replay tool accepted 70 complete 10-second windows across the capture,
including stationary periods. Median per-window maximum disagreement: 0.49 degrees.
Worst disagreement: 52.82 degrees. These compare prediction with recorded GNSS;
GNSS is not surveyed heading truth. Root cause is not isolated; Auto remains held.
See heading_replay_report.json for individual windows and method.

## Encoder distance

Only two 3-second straight moving windows passed the exploratory Fixed-position,
freshness, gyro-rate and wheel-continuity filter. Median ratios were approximately
11,976 left and 12,128 right ticks/m. Short endpoint chords, source timing and antenna
geometry limit this result. These are exploratory measurements, not replacement scales.
Keep the reviewed 11,324.463159335863 left and 11,303.42226070444 right ticks/m unchanged.
See encoder_distance_preliminary.json for selected windows and thresholds.

## Replay checks

The existing sensor replay templates and drawing functions were reused.
Offline JavaScript contract checks passed: stepping, event filtering/jumps, map zoom,
chart window/seek, end/restart and playback. This is a mocked DOM/canvas check,
not a browser screenshot review. Once-anchored IMU is shown in the heading chart;
the separate navigation mask transitions are in parked_heading_mask.json.

## Reproduce

python field_testing/tools/build_tractor01_sensor_replay_20261128.py --evidence-root field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28 --output-dir field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay

python -m tractor_rpi.tools.phase1_heading.replay_20261125 field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28 --output field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay/heading_replay_report.json

node field_testing/tools/check_sensor_replay_ui_20261128.cjs field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay/replay_20261128_manual.html
