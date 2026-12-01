# Field shutdown evidence checklist

December1 interrupted-collection recovery: if collection already stopped the
phone/producer/recorder and then failed, use the collector's `--resume` option.
It verifies inactive timer state and zero process IDs for services, and requires
a same-boot saved Pause snapshot. It does not require live recorder IPC or
restart acquisition. The original attempt incorrectly checked a timer's missing
MainPID as though it were a service; this is corrected. Keep original evidence
folders; the resumed archive includes them. Do not rerun normal collection with
the recorder stopped, and do not restart services just to package the files.

Established November 30, 2026, after phone logs were missing from the Manual-run export.

Use this checklist before shutting down Tractor01 after EVERY field session.
Park securely, blades OFF, engine OFF and handheld Pause before collection.
Keep control available until parking is complete; do not stop it while moving.

December1 prepared full-day collector:
`sudo python3 -m tractor_rpi.tools.collect_field_day_20261201 --parked-engine-off-pause`.
First close the mission dashboard with Ctrl+C and wait for its prompt. The tool
requires fresh actual/requested Pause and no Pure Pursuit process, then stops
phone, producer, power logging and recorder for a stable capture. Phone control
will disconnect; do not drive afterward. It preserves all daily files across
boots, copies both phone-log families from nested log folders, includes journals
and mission evidence, retains incomplete segments with warnings, and verifies
archive member hashes plus an external SHA256 sidecar. It never deletes sources
or shuts down automatically. Independently verify the downloaded archive before
operator shutdown. Router/base logs on other machines are separate evidence.

1. Record maneuver times, unexpected events, engine-off time and engine hours
   with `mark`. Leave about 20 seconds of stationary telemetry.
2. Seal the continuous recorder through its `seal` IPC operation. Capture
   continues; collect ALL closed segments spanning preparation, driving and
   parking, including metadata and SHA256SUMS, not just the last segment.
3. **Always collect BOTH phone log families:**
   `wifi_primary_control_*.jsonl` (server commands/events) and
   `phone_flight_recorder_*.jsonl` (client timing/lifecycle/link observations).
   Check the installed `tractor-phone-arbitrator.service` command for `--log-dir`;
   its default is `/home/al/field_logs`, outside the daily folder. Include every
   session overlapping the run, even if its filename has the previous date.
   Copy them to `/home/al/field_logs/YYYY-MM-DD/phone_logs/` before packaging.
   Do not move/delete originals or include authentication URLs/keys in Git.
4. These phone logs are independent of recorder sealing. Prefer closed logs;
   for a still-running phone service, label the copy with its capture time and
   describe it as a snapshot. Copying can omit later/buffered rows. If complete
   closure is needed, stop the phone service only after parking is finished
   and no further handheld control is needed, then copy its flushed logs.
   Do not restart services merely to collect evidence. Record missing files
   explicitly; do not claim a complete export when either family is missing.
5. Include daily preflight reports, pilog CSVs, operator notes, relevant service
   journals and installed service/drop-in configuration. Preserve boot/session
   identity and collection time. Keep copies as siblings of sealed segments;
   never add files inside a sealed/checksummed segment.
6. Package the daily evidence, generate a SHA-256 sidecar, copy the archive AND
   sidecar off Tractor01 to the field laptop, and independently verify the
   archive hash there. Confirm the archive actually contains both phone-log
   families and the full run's telemetry. Retain Pi originals.
7. Only after off-Pi verification, perform the normal RPi shutdown and wait
   for completion before removing power. Internet is not required for local
   Ethernet transfer. A Git push or an ntfy notice is not an evidence backup.

This checklist changes collection instructions only. It does not relocate the
running phone service's log destination or install automatic collection.
