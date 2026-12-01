# November 30 replay

Open replay_20261130_manual.html. Orange is the recorded latest-GNSS-anchor
prediction; blue is once-anchored gyro heading. Use event search for Stop, PAUSE,
or operator notes. Review segments_20261130.csv and pause_events_20261130.csv.
See REPORT.md for detection thresholds, timing limits and PAUSE evidence.

Rebuild: run analyze_manual_segments_20261130.py, author its CSV matrices with
the bundled spreadsheet runtime, then build_tractor01_sensor_replay_20261130.py
with --evidence-root pointing to the verified day and --output-dir to this folder.
check_sensor_replay_ui_20261130.cjs checks offline playback/drawing contracts.
