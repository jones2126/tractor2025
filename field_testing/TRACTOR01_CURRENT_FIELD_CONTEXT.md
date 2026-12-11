## December 11 active mission dashboard — prepared, not yet installed

The development checkout prepares a boot dashboard with **Startup** and a
mission selector for reviewed TXT files in `missions/active/`. The new workflow
uses manual dashboard preflight and standard GNSS. North is the only initial
mission. The updated bridge checks dashboard run identity and continues joining
the existing live safety inputs. See `tractor_rpi/setup/ACTIVE_MISSION_DASHBOARD_20261211.md`
for deployment and rollback. The older test launcher commands below document
historical runs. The launcher is archived under `tractor_rpi/archive/phase1_heading/`.

## December 3 phone communication policy — prepared, not installed

Al approved five-second time-only AUTO phone-loss tolerance, replacing 30 s/30 m.
Base bridge unit and field activation select TRACTOR_COMMUNICATIONS_DEGRADED=5S_TIME_ONLY.
The independent phone freshness threshold remains 500 ms. Timer starts when the
supervisor detects stale phone; elapsed >=5 s while stale latches Pause. No distance
limit or new phone-only speed cap. All other local safety checks must remain green.
The phone timer is separate from the shared heading/position assistance budget.
Brief reconnects retain the incident origin. Five continuously fresh and locally
healthy seconds clear an unexpired incident. A latched stop requires stopped Pause
acknowledgement. Manual phone loss still stops. Independent Pure Pursuit and Teensy
watchdogs are unchanged. No firmware change. Not installed or field validated.

Install the reviewed bridge unit and re-enable the selected field package only
while parked, engine off, blades off and handheld Pause. Verify effective setting,
communications_degraded_preauthorized=true, and preflight. Old installed 30S_30M
settings fail closed with new code unless overridden by updated field activation.
Do not use full phase1 disable as a communications rollback: it removes pose settings.
December 2 cusp findings remain in force; this is not approval to retry that route.

# Tractor01 current field context

Last updated: 2026-12-02 (assisted-position field arrival commands)

## First corridor stop geometry review — December 2

Focused replay/report: sites/62_Collins_multi_boundary_20260915/analysis/20261202_first_corridor_turn.
Exact180-degree route reversal at fileWP1908/index1907, progress380.856855m;
positive1m/s, outgoing route retraces61pairs (~12.2m), no continuous forward
turnaround connector. Adjacent arcs ~2m radius are not the central impossibility.
Lookahead target physically shrinks to0.274m, demanding0.142m unclamped pursuit
radius at12:35:49.845; corridor stop12:35:51.995 followed; Manual repositioning
enabled AUTO12:59:51.693. November11 maximum progress380.857m corroborates location.
No route/controller changes. Review geometry/clearance before another attempt;
do not simply raise CTE gate to bypass this cusp. Historical hard-turn radii are
antenna traces, not surveyed chassis/deck clearance or a guaranteed planning limit.

## December 2 end-of-day / home analysis

Mission ended and full-day collector completed with107files,8phone logs,no warnings.
Downloaded archive175555118bytes and SHA2560c52bf752ce05150ac8854bdcf56d23631fb712516a3d2d36d5d74dcea9142cc
verified along with all daily/segment hashes. Pi clean atd02af34 at collection;
Al subsequently pulled documentation825b2bf. No further live motion/service action
is implied by the historical start instructions below; Al is home.
Replay/report: sites/62_Collins_multi_boundary_20260915/analysis/20261202_assisted_boundary_auto.
Actual assisted AUTO sample exposure45.25s across36degradation sub-episodes.
Seven expiry stops; two legacy lookahead corridor stops; one phone-link stop.
Both corridor stops had healthy GNSS. Second stopped at656.385m (~95.1% route
progress), routeCTE0.292m versus lookahead2.035m. No later actual AUTO;
controller progress662.586m includes Manual/non-AUTO. Full mission not completed.
Assisted position routeCTE derives from estimated pose, not independent truth.
No production code or stop-limit changes in offline review; source/authority/
timing caveats in REPORT.md. Preserve original Pi daily evidence pending review.

## December 2 latest live checkpoint — activation PASS

Al supplied initial preflight122143 and post-activation preflight122214 PASS.
Assisted position readiness=True, reviewed calibration digest7ae17b8b5373ac742d46826d571e2a83edf146c6dca3984213830b4d7f472b98,
shared5s/cap0.5m/s, IMU calibrated with fresh heading anchor, both wheels healthy.
Recorder session cfc83d263ecb4623bc1070e0e5640783, segment telemetry_171610_879678Z,
error=None/losses0. Earlier session also exists; collect all December2 data.
The package is NOW enabled for this boot; earlier 'activation not succeeded'
statements below describe the prior checkpoint. No AUTO completion claimed.
Next: engine on/bladesOFF, Manual to start, stop/PAUSE/disengage, dashboard
Start Mission, PASS/READY, engage while PAUSE, handheld AUTO.
Dashboard remains open; no code change or service restart required by this note.

Morning root causes and pending improvements are recorded in
[December 2 startup review](../obsidian_vault/02-testing/20261202-startup-debugging-and-assisted-position-activation.md).
Observed blockers: transient PID530 stty prevented boot USB recovery; later
restart recovered41 samples; startup +/-8-tick quiet gate rejected operator-confirmed
stationary +/-24-tick variation. Al approved +/-32 (d02af34), then calibration
and initial/post-activation preflights passed. Generic missing-pose message
obscured that the activation had aborted before enabling navigation.json.
No further code changes requested; document/review before improving startup.

## December 2 live calibration correction

Al confirmed tractor stationary, engine OFF, Pause/zero steering PWM, JRK neutral
2836/2836, GPS speed at most 0.017 m/s, with encoder samples up to +24/-19 ticks
per 100 ms. Previous +/-8-tick gate repeatedly prevented IMU calibration.
Startup-only allowance raised to +/-32 ticks/100 ms, interval scaled; raw ticks,
wheel scales, runtime assistance/lease limits and other calibration checks unchanged.
Producer restart required to load the change; keep engine OFF and arm calibration
with canonical --confirm-engine-off preflight afterward. Dashboard may stay open,
but no mission start until initial and post-enable preflights pass.
Cold boot earlier skipped left recovery because PID530 stty owned the port through
all eight checks. stty later exited; a producer restart ran targeted USB recovery
and restored 41 advancing samples. Source of boot-time stty remains unisolated.
Assisted-pose activation has not yet succeeded; empty service environment and no
navigation.json were observed. Do not assume the new assisted mode is active.

## December 2 immediate field procedure

Read the field package's **December 2 field arrival — first commands** section:
[field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/README.md](../field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/README.md).

Run one command at a time. Engine OFF, stationary, blades OFF, handheld PAUSE.
If a step fails, remain stopped and review the failure before continuing.
If the first command prints local edits, preserve/review them; do not reset or discard.

1. Synchronize:
```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main
```
2. Verify the assisted-position package:
```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify --boundary-auto --position-assisted
```
3. Enable and require initial AND follow-up preflight PASS:
```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --boundary-auto --position-assisted --stationary-engine-off-pause
```
This restarts producer/bridge and restores phone control. Left USB recovery is conditional,
not an unconditional reset; a completed check/recovery earlier this boot is not repeated.
If encoder readiness fails, collect the startup result instead of repeatedly restarting:
```bash
sudo journalctl -b -u calc-publish-position.service --no-pager -o cat | grep -E 'LEFT ENCODER STARTUP|Encoder L'
```
4. Only after PASS, start engine (blades OFF), then start dashboard in a dedicated PuTTY:
```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 dashboard --boundary-auto --position-assisted
```
Open printed dashboard URL, click START VOICE GUIDANCE, refresh handheld; keep PuTTY open.
MANUAL to start → stop/PAUSE → disengage transmission → Start Mission →
PASS/READY FOR GUARDED AUTO → engage transmission while PAUSE → handheld AUTO.
Do not manipulate the mechanical release while moving.

At the end: park, motor OFF, blades OFF, handheld PAUSE; mark observations; leave about
20 seconds stationary capture; Ctrl+C dashboard and wait for its prompt. Then:
```bash
cd /home/al/tractor2025 && history -a && sudo python3 -m tractor_rpi.tools.collect_field_day_20261201 --date 2026-12-02 --parked-engine-off-pause
```
Keep 20261201 in the module name; --date selects today's folder. Collection disconnects
phone control and stops recording. No further driving. Download archive AND .sha256,
verify the downloaded hash, then shut down. No separate manual seal required with collector.

## Latest home preparation — assisted position, December 1

This section supersedes historical live-state/next-action checkpoints below.
December 1 archive is downloaded and independently verified. No Tractor01
deployment or service operation occurred during this home preparation.
Al approved encoder-assisted position with retained IMU heading, one shared
5-second allowance and 0.5 m/s cap whenever either source is assisted.
Same boundary package is prepared under mission_plans/
20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED; read its README before field commands.

Existing field tool `tractor_rpi.tools.phase1_heading.field_test_20261125` gains
`--position-assisted` together with `--boundary-auto` on verify/enable/dashboard.
Engine-off enable loads reviewed November 19 scales and requires assisted-position
readiness in preflight. No new service or firmware. Temporary boot-only settings;
default/old heading-only command is not silently upgraded to assisted position.
Same start sequence: engine-off PASS, engine on, dashboard/voice, Manual to start,
stop/PAUSE, transmission mechanically disengaged, Start Mission, PASS/READY,
engage while PAUSE, then AUTO. Do not start a second UDP 6009 recorder.

Desktop replay: 29 eligible 4.9 s position masks, existing scales unchanged,
endpoint disagreement median0.094/P950.222/max0.235m against recorded Fixed GNSS.
129 targeted software tests passed; field behavior unvalidated. IMU/encoder
gaps fail support and require a new Fixed position anchor; shared incident cannot
be renewed by losing the second source. Handheld adds action-first guidance and
advisory distance/bearing/facing heading to an unambiguous permitted resume point.
Route recovery bounds remain unchanged; no automatic return or path-clearance proof.
Pull next field day, activate while engine OFF, require full PASS and refresh
handheld. Follow the new package, not historical commands below.

This is durable operational context for assistants helping Al with Tractor01.
Read it before proposing field commands. It records established facts and
required command paths; it does not authorize motion, blades, firmware changes,
service changes, or a mission.

## December 1 current field checkpoint

**Verified offline result:** downloaded full-day archive130774783bytes matches
SHA25643ef4e1f83d5bd39a52b064e8ed2511259ee26f6f114960c265a64815277f6b0.
All121 daily input hashes/eight segment manifests verified; six phone logs.
Replay/report: site analysis/20261201_imu_boundary_auto. Four actual Auto stops:
14:34:49.488,14:36:12.611,14:36:45.727 (positionDGPS, healthy heading), and
14:39:10.017 (RTKFloat plus heading degraded). Phone fresh at all four. Extra
retry14:36:53.952 was~0.18s before controller stability and latched Auto-not-running;
Pause14:37:02.901 thenAuto14:37:06.040 resumed. Final five-second pose budget
expired while already stopped; toggling could not restore support. Both GNSS
healthy14:41:42.118, but after Manual relocation next2m recovery window was
11.51m away; a same-phase point~13.58m ahead lay outside permitted progress.
LaterAuto14:42:46.739 failed inside_route_corridor. Manual return data must not
be treated as AutoCTE. Actual assisted output observed in three short intervals,
88rows (~4.4s), CTE median0.103/P950.191/max0.214m; not validation of moving5s
expiry or full boundary completion. No control policy/code changed in analysis.
All30 accepted mode selections and timing/geometry limits are in the report.

**Collection interrupted:** ebc15e2 stopped phone, producer, pilog and recorder,
then incorrectly rejected pilog.timer for lacking MainPID. No archive claimed.
Initial safe Pause snapshot/diagnostics and all raw files are retained in today's
shutdown_evidence folder. Corrected collector adds --resume: requires acquisition
stopped and same-boot saved Pause, handles timer ActiveState independently from
service MainPID, and never restarts acquisition. Al remains parked, engine OFF.
Next action is pull corrected tool and collect with --resume, then download and
verify archive/sidecar before shutdown. Do not run normal initial IPC gate now.

**Post-run:** Al reports Auto boundary mission ran until a safety stop could not
be cleared. Al switched to Manual, returned to parking and stopped the motor.
Exact stop reason/time not yet reviewed. Al pressed Ctrl+C in dashboard PuTTY.
Preserve ALL December1 evidence, especially pursuit/dashboard logs, both phone
families, all recorder segments across boots, and journals/diagnostic snapshot.
Prepared `tools.collect_field_day_20261201` collects a stable full day after
actual Pause/no-controller checks, stopping phone/acquisition/recorder. No more
driving after collection. Do not shut down until archive+sidecar copied off Pi
and independently verified. This is the current task; earlier field-start notes
are history, not instructions to restart a mission.

**Latest field result:** startup revision3ed029a installed by Al. On service
restart it found no owner, saw initial silence, reauthorized only left5879620,
and reported LEFT_RECOVERED with41 advancing ENC samples. Subsequent boundary
enable passed initial and post-restart canonical preflights at14:17/14:18 Eastern:
both wheels50samples/5s, calibrated IMU, latest-native anchors, EKF OFF and recorder
healthy. This proves stationary recovery, not a successful new cold boot.

Al corrected the operator sequence: engine start; dashboard; START VOICE GUIDANCE;
Manual drive to start; stop/handheld PAUSE; physically disengage transmission;
dashboard Start Mission; wait for preflight PASS and READY FOR GUARDED AUTO;
while still PAUSE engage transmission; then select handheld AUTO. Never operate
the mechanical release while moving. It is not sensed by JRK telemetry.
Dashboard/voice adapter and current-starter integration prepared December1;
not yet field tested. Use `field_test_20261125 dashboard --boundary-auto`, not
the frozen old dashboard/private-logger launcher. See AGENTS.md's current
operator mission-start sequence. Voice is dashboard browser speech, not voice notes.

**Latest:** Al uploaded left_encoder_dual_address_20261201 successfully, then
captured regular 100 ms ENC,L rows, valid0x40, discovery_attempts=1 and no errors.
This verifies normal acquisition, not retry-after-delay behavior. Al then fully
powered down, reconnected 4.1 and cold-started. Both Teensys enumerated, all four
services active, GPS/heading eventually passed, but left samples absent and IMU
uncalibrated again. Recent left events empty; hook again skipped ownership check.
Main 4.1 is now connected, producer/bridge/phone/recorder running; initial boundary
enable failed before changing Phase 1 settings. Do not assume scanner still runs.

Prepared startup revision waits for transient owners, records fuser/owner evidence,
does not consume a one-shot opportunity on ownership/missing-device/probe skips,
and retains one completed assessment/recovery per boot. New marker dated20261201;
drop-in TimeoutStartSec180. A healthy/error-reporting encoder is not reauthorized;
only silent, unowned serial5879620 is targeted. No firmware upload needed for
this helper update. This revision has not yet been installed/tested on Tractor01.
The historical scanner/upload checkpoints below precede this cold-boot result.

Al is in the field, engine OFF. Boundary verification passed but initial
activation stopped before any Phase 1 service/settings changes: GNSS passed,
left encoder silent, IMU uncalibrated. Boot recovery reported
SKIPPED_PORT_OWNED_OR_CHECK_FAILED; after stopping producer, fuser exit 1 had no
owner/errors. A manually scoped helper restored bytes but no ENC samples.
Firmware reported neither 0x40 nor 0x43 acknowledged at its one-time startup scan
and remained locked. This does not establish what blocked the boot ownership check.

Producer, phone and bridge are stopped; main Teensy 4.1 disconnected. Al uploaded
the diagnostic scanner to left serial 5879620. Repeated scan now finds exactly
0x40, AGC38/diag0x01/magnitude4651–4655 and angle1026–1027. Upload restarted the
MCU, so the cause of earlier missing responses remains unisolated. No permanent
sensor address/configuration was changed. Left is currently running scanner,
not normal encoder firmware; do not reconnect/start production until restored.

Al requested indefinite discovery retry, not a 60 s timeout. Updated normal
left firmware retries every 2 s until exactly one address is validated, reporting
ERR address_discovery_wait and ACK/validation details. No ENC while waiting.
Once selected, address stays locked; baseline established before movement output.
Identity left_encoder_dual_address_20261201. Both normal/explicit-0x43 builds
compiled locally; this version has not yet been uploaded to Tractor01's left
board. Existing guarded upload still requires only left Teensy connected for
automatic mode. Restore with left_encoder_auto, verify actual ENC,L/status,
then reconnect 4.1 and restore services/preflight while engine off/Pause.

## November 30 current field checkpoint

**Latest Al decision, after home analysis:** expected covered-parking degradation
starts at 14:38:06 (wood roof, nearby metal, overcast; cause not isolated). Prepare
the previously driven full boundary for actual supervised Auto CTE/steering test.
Assisted heading allowance is now **5 seconds**, cap **0.5 m/s** during assistance;
RTK Fixed still required. Existing 5 s confirmed-heading incident-clear period
remains. Latest anchors use source-time gyro alignment; report both application
and measurement age. EKF OFF. `--boundary-auto` selects the new November 30
package (full old route, approximately 690 m, unchanged coordinates/lookaheads).
See its README for stationary activation, fresh preflight, controller-in-Pause,
operator Auto and collection steps. Not yet installed on Tractor01. The older
30 m launch hold remains, and historical 10 s notes below are superseded.
Additional pursuit fields distinguish route CTE from legacy lookahead lateral
error, plus heading source, assist elapsed and correction/measurement age. No
new CTE stop threshold, route geometry or firmware change.

Home heading-readiness analysis is in site `analysis/20261130_heading_readiness/`.
Two natural heading losses retained healthy RTK throughout, lasting 1.40/1.25 s;
recovery reference disagreements were 0.26/0.47 degrees. Artificial 6/10 s masks
are overlapping diagnostics, not independent tests. The largest outlier exposes
an anchor applied to an already 0.190 s old heading during a fast turn; a small
correction age is not source measurement freshness. Source-time alignment is an
offline counterfactual only. Assisted Auto remains held; no runtime fix/release.

Every field shutdown must follow `field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md`.
Both phone-server command logs and client flight-recorder logs must be copied
into the daily `phone_logs/` folder and verified in an off-Pi export. Recorder
sealing alone does not include them. No automatic relocation is installed.

Al completed the Manual two-square run and returned home. The downloaded
manual_run_20261130.tgz and all seven segment manifests were verified. Offline
replay, inferred stop/travel CSV and investigation are in
`analysis/20261130_manual_sensor_replay/` under this site's field-testing folder.
Operator marked backing/start at 14:27:40 Eastern and motor off at 14:39:44.
The mid-run PAUSE at 14:32:03.675 followed brief phone-link staleness; position
and heading were healthy. Received reason "operator requested Pause" does not
prove a button press: phone heartbeat expiry can also latch Pause. Al does not
recall pressing it. Exact cause remains unconfirmed without phone logs, absent
from the bundle; Tractor01 was unreachable during home analysis. Manual continued
through other RTK degradations. No control policy changed. Stop intervals are
inferred measurements, not confirmed square boundaries; see the replay REPORT.md.

Later operator-confirmed progress: startup hook installed; LEFT_RECOVERED
reported 41 valid advancing samples after initial silence. Latest-anchor
activation passed its initial check, then its post-restart check ran before
calibration finished. Recorded confirmation 18:56:14 UTC was followed by
calibration PASS 18:56:40 UTC (26 s, beyond the fixed 16 s preflight wait).
Canonical preflight at 14:02 Eastern subsequently passed all checks; latest
mode was verified with correction age 0.016 s and EKF off. Recorder session
7c1d69ad9fdb4689b01f83a48b107fd4, current segment telemetry_185841_484248Z.
Do not restart services simply to restore the mark shell command.

`tractor_rpi/setup/field_mark.sh` and FIELD_MARK_20261130.md prepare the shell
helper, replacing the supplied .bashrc mark() function with a source line.
It appends Eastern notes to field_logs/YYYY-MM-DD/operator_notes_YYYY-MM-DD.txt;
include operator_notes_*.txt in run exports. Installation is a separate shell
edit, not a service change. Preserve old notes and the generated .bashrc backup.

Al is back at Tractor01. Initial latest-anchor activation preflight failed
before any test settings were changed: position RTK Float, heading Fixed and
healthy, fresh corrections, Encoder L silent, IMU uncalibrated, R healthy.
The report does not establish shed/multipath/weather as the cause of Float.
Finish relocation, then park engine OFF/Pause before calibration/restarts.

A bounded once-per-boot left USB recovery is prepared as an additional pre-start
drop-in, not installed by Git pull alone. It probes serial 5879620 exclusively;
only total silence permits one identity-checked USB reauthorization. Any ERR
or other bytes suppress reset. No firmware upload, hub/main-Teensy reset, runtime
loop or I2C configuration change. Firmware already checks 0x40/0x43 at startup.
Failed recovery leaves canonical readiness failed while allowing GPS acquisition.
Read `tractor_rpi/setup/LEFT_ENCODER_STARTUP_20261130.md` for the scoped install
command and stationary validation. Installation/field recovery are pending.
141 relevant desktop tests passed. The separate GNSS Float issue remains open.

## November 29 home analysis and next Manual run

**Latest agreed direction:** defer EKF/wheel/steering heading fusion. The next
test uses `enable --stationary-engine-off-pause --latest-heading-anchor`, which
selects each new healthy native GNSS heading as the gyro fallback anchor and
explicitly sets EKF observation OFF. The existing joint Fixed-position/healthy-
heading gate is unchanged; the producer's default remains five-second anchors.
No Auto release. Read
`obsidian_vault/02-testing/20261129-next-field-test-latest-gnss-imu.md` for the
current commands. This supersedes the EKF-observation field instructions below
for the next outing. 129 targeted desktop tests passed; field deployment pending.

Al is home, not at Tractor01. No remote services were changed. A new opt-in
`--ekf-observation` flag on the existing field tool's `enable` action records
internal candidate headings only. Default OFF; current navigation and Auto hold
are unchanged. No new process, port, serial owner or status-query cadence.
Internal EKF classes live in `position_model.py`. Candidate faults disable only
observation; all outputs are marked invalid for control. Existing recording
captures the added `heading_observation` block through pose IPC.

Offline Event 3 pre-correction disagreement was about 0.68 degrees for the EKF
and 0.18 degrees for latest-native-GNSS-anchor prediction. Seven synthetic masks
gave median/worst maximum disagreement 2.30/7.25 degrees for gyro/GNSS EKF,
2.27/7.23 for nominal-model EKF, 2.56/6.26 for latest-anchor predictor. No method
wins every case. Geometry, noise/correlation, body-Z projection and timing remain
unvalidated. The next Manual squares collect comparisons; no Auto release.

Read `obsidian_vault/02-testing/20261129-ekf-heading-offline-and-manual-observation.md`
before suggesting activation commands. The recorded experimental five-second
predictor is separate from the healthy GNSS heading selected for navigation.

## November 28 Manual observation result

Temporary Phase 1 activation and post-restart canonical preflight passed.
Al drove two manual squares approximately 13:25-13:40 EST. Engine was off
before the parked 12-second mask. Downloaded archive and all four manifests
verified on Windows. Producer assistance began 13:40:08.932, became unsupported
at elapsed 10.049611 s, and confirmed GNSS returned 13:40:20.932. This verifies
parked producer status, not a moving supervisor stop. Offline replay accepted
70 windows with worst GNSS disagreement 52.82 degrees; Auto remains held.
Only two preliminary straight wheel-distance windows qualified; existing scales
are unchanged. Replay and initial findings: Collins site analysis directory
20261128_manual_sensor_replay. Temporary settings remain until disabled/rebooted.

## November 25 Phase 1 candidate

Observation settings enabled November 28; assisted Auto remains held. Read
`field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261125_PHASE1_HEADING_DRAFT_UNTESTED/README.md`.
Temporary `/run` drop-ins preserve canonical services, the Heading RAM-write and
readback hook, preflight and the boot recorder. No firmware upload is required.
Agreed assisted policy is 0.5 m/s and 10 seconds, time only. Phase 1 requires
RTK Fixed position; position assistance is Phase 2. Replay showed up to 19.43
degrees disagreement: assisted Auto is held for accuracy review. The field
package supports an observation-only Manual test first. Reboot removes the test
drop-ins. Do not run the frozen private-logger launcher.

## Command-path rule

### November 28 left-encoder diagnostic checkpoint

Al confirmed main Teensy 4.1 disconnected; producer/bridge/phone stopped for
guarded left firmware work. Temporary scan consistently found 0x43, not expected 0x40;
readout AGC37/diag0x01/magnitude4705-4706/angle10743-10746 is consistent with
AS5048B. Physical power cycling and original firmware re-upload had not cleared
the 0x40 NACK. No sensor settings/OTP were changed. Explicit normal-encoder build
`left_encoder_0x43_auto` was uploaded by Al and its direct serial read showed
51 ENC,L rows over 5 seconds, 100 ms device intervals, no ERR rows and parked
delta ticks between -5 and +5. Normal encoder acquisition is restored at 0x43
in this stationary sample; moving response and reboot stability are not yet
validated. Main Teensy 4.1 was still disconnected and services stopped when
these readings were supplied. The original
`left_encoder_auto` at that checkpoint still targeted 0x40. Al subsequently
requested dual-address startup discovery: the normal build now validates 0x40
and 0x43, accepts exactly one responder, and locks its choice until restart.
Neither/invalid/both responders cause a locked fault with no ENC samples.
Runtime failures never switch addresses. Status comments repeat selected address
every five seconds. Al uploaded this updated build and supplied regular ENC,L
rows plus status confirming 0x43, valid43=1 and no startup bus fault.
A subsequent full cold boot reproduced complete left serial silence despite
normal service startup; right encoder and IMU samples continued, but left
silence blocked stationary calibration. Direct exclusive 12-second serial read
also returned no bytes. Producer stop ended in failed/timeout with MainPID=0.
After checking no serial owner, targeted USB reauthorization of 5879620 restored
regular 100 ms ENC,L rows, no errors, selected/validated 0x43. Device clock was
1012879 ms rather than near zero, so firmware/selection persisted without a
whole-MCU reset. This does not identify a host-versus-device USB root cause or
establish unattended boot reliability; do not add blind reset loops. Main 4.1
is reconnected on this boot. Producer remains stopped pending deliberate start
and fresh engine-off calibration/preflight. The separate fixed 0x43 build
remains available. Require valid ENC,L rows and restore the
main controller/normal services deliberately before stationary calibration and
preflight. Address stability and the cause of its difference remain unverified.

PuTTY normally opens in `/home/al`, while the Tractor01 repository is:

```text
/home/al/tractor2025
```

Never assume the shell is already inside the repository. Every proposed
repository command must either:

1. begin with `cd /home/al/tractor2025`; or
2. use an absolute path below `/home/al/tractor2025`.

## Current installed runtime â€” November 19

This section supersedes older dated preparation/installation checkpoints below.
Canonical stationary preflight, engine off, stopped in Pause, blades disengaged:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tractor_preflight --expected-firmware teensy_main_20261110_rpi_command_lease_v5 --confirm-engine-off --heading-wait-seconds 120
```

Require `MISSION PREFLIGHT PASS`; a FAIL never permits Auto. A PASS does not
itself authorize movement. Confirm current commit/clean tree before field work.

- Production producer: `calc-publish-position.service`, alias `rtcm-server.service`.
  Owns F9Ps, IMU, encoders and RTCM forwarding. Its ExecStartPre still writes the
  Heading moving-base profile to RAM and independently reads back 22 values.
- Production bridge: `tractor-teensy-bridge.service`, alias
  `tractor-rpi-arbitrator.service`, sole `/dev/teensy` owner, unchanged v5 command
  safety selection. Retired `teensy-bridge.service` remains masked.
- Phone: `tractor-phone-arbitrator.service`, local TLS `https://192.168.8.20:8765`.
  Depends on bridge alias; stopping bridge can stop phone. Local-control-ready
  ntfy does not mean full preflight or calibration passed.
- `tractor-telemetry-recorder.service`: independent boot recorder, sole UDP 6009
  owner; receives status UDP 6003, router TCP 6005 and native sensor/pose/event IPC.
  Daily Eastern folders `/home/al/field_logs/YYYY-MM-DD/telemetry_<UTC>/`, 15-minute
  segments with closed hashes. No separate legacy field or standalone IMU logger.
- `tractor-startup-preflight.service`: consolidated one-shot readiness/full test,
  300-second readiness wait, 600-second service timeout. An earlier failed unit
  state persists after a later successful manual preflight; it is not a live
  reflection of the last manually run test. Local reports survive ntfy failures.
- Four raw GNSS copies still publish at about 20 Hz to 6002/6009/6010/6013.
  Each unicast consumer gets its own port. Experimental pose is IPC-recorded,
  `valid_for_control=False`; Pure Pursuit still uses raw GNSS, not fused pose.
- Left Teensy 3.2 serial `5879620`; right encoder serial
  `F5CB3C7E51514A4E43202020FF142006`; tractor Teensy 4.1 serial `16883790`.
  Resolve USB identity, not ttyACM index. Left USB cold-boot silence remains an
  unresolved issue; targeted reauthorization restored output without reflashing.
- Commissioned steering: right191/centre525/left885; JRK neutral2836; firmware
  `teensy_main_20261110_rpi_command_lease_v5`.
- Ethernet192.168.8.20/24 gateway192.168.8.1; maintenance/dashboard via
  ZeroTier192.168.193.76 (dashboard normally8088). `0.0.0.0` is a listen address,
  never the address the operator enters. Review dashboard may intentionally show
  no controller before it is launched.
- Frozen November4 launcher uses a competing private logger/old preflight and
  must not run unchanged with the consolidated recorder. No Auto successor yet.

Read AGENTS.md's startup walkthrough for exact waits/notices/calibration gates.
Do not restart healthy services just to rediscover current-boot readback proof.

## Raspberry Pi throttling monitoring

Operator-confirmed live Tractor01 behavior as of 2026-11-11:

- Boot produces an ntfy notice containing `vcgencmd get_throttled` state.
- A healthy current boot reports `throttled=0x0`.
- If a power/throttling problem develops during operation, repeated ntfy
  notices are sent.
- Al reported that this state is also retained in operational telemetry.

Do not ask Al to rerun `vcgencmd get_throttled` merely to discover a value he
has already supplied for the current boot. It remains legitimate as an explicit
preflight gate or when diagnosing a new power alert.

November19 source discovery: `pilog.service` executes `/usr/local/bin/pilog.sh`
as root, every2min via `pilog.timer`, first run about30s after boot (accuracy10s).
It records Pi5V, throttling, load1/load5, ARM MHz, temperature and uptime. The
captured script sends a boot ntfy only; reported repeated runtime alerts still
need their own source traced. Load averages do not measure CPU utilization percent.

Daily-storage replacement installed by Al November19 at13:00 EST. Installed
`/usr/local/bin/pilog.sh` matches `tractor_rpi/setup/pilog/pilog.sh`. Verified
new sample: `/home/al/field_logs/2026-11-19/pilog_2026-11-19_130000.csv`,
5.04108V, throttled0x0, temperature41.7C. Timer remains active.
Daily rollover uses Eastern dates; files are siblings of sealed telemetry segments.
Notification correction prepared, not yet installed: independent RAM pending/sent
markers preserve a boot power report containing Pi5V voltage and sample time.
Network/HTTP failures retry on subsequent two-minute samples (5s connect/10s total
attempt); only HTTP2xx acceptance marks sent. Existing installed script has only
a first-run retry window and can permanently miss its boot notice. See
`tractor_rpi/setup/pilog/README.md` and `migrate_pilog.py --update-notifier`.


Legacy33 CSV files archived at
`/home/al/field_logs/2026-11-19/pilog_legacy_archive_20261119T180000Z/`.
Archive SHA256 `6bfd5aa1ba6c98d553b17e8d0e2767e5c042bfe1aab1a07e0d0b94079c6cdf2a`;
archive and every original file hash independently verified on Windows under
site `runs/20261119_pilog_legacy/` (ignored by Git). Al authorized removing old
originals after verification; removal needs his PuTTY sudo command because
noninteractive SSH lacks sudo credentials. Rollback backup retained:
`/var/backups/pilog-migration-20261119T180000Z`. No control services restarted.
Frozen collector still defaults to `/var/log/pilog`; provide explicit daily-folder
paths for new power logs and include the sibling CSV in manual collections.

## Dashboard interpretation before controller start

The review dashboard intentionally cannot start Pure Pursuit. Before the
mission controller exists:

- `Last fresh controller telemetry: never` is expected.
- `Recovery lockout: waiting for stable control` is expected in the review
  dashboard because its legacy stability calculation requires controller
  telemetry that the disabled dashboard never starts.
- Those two labels alone do not indicate a phone, Teensy, GPS, or actuator
  fault.

Live bridge values must still show Pause, zero steering PWM, neutral
transmission, fresh RTK Fixed position, fixed/valid heading, acceptable heading
accuracy and baseline, and no actuator fault.

## Current outer-perimeter package

The current reviewed boundary package is:

```text
field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/
20261104_PHONE_ARBITRATOR_OUTER_PERIMETER_DRAFT_UNTESTED
```

Route identity:

- Stable asset: `62COLLINS-OUTER-PERIMETER-20260928`
- 3,462 waypoints
- 689.949 m
- 1.00 m/s
- clockwise
- route SHA-256:
  `b47660b4c74d5e26ca5d9448f069fd7193c068cf62e3c0b62d5c083d9aed4d64`

Keep review/dashboard inspection, preflight approval, physical movement, and
blade authorization as separate decisions.

## Current 2026-11-11 commissioning evidence

- Firmware v5 compiled and uploaded successfully from GitHub `main` commit
  `755bde9`.
- Production services restarted successfully after reboot.
- Straight steering settled at pot `526` for center target `525`, with zero PWM
  in Pause and no steering fault.
- Full-left test: pot `881`, target `885`, zero PWM, no fault.
- Full-right test: pot `194`, target `191`, zero PWM, no fault.
- JRK supply telemetry: `12.57 V`, valid; handheld multimeter: `12.5 V`.
- Transmission actuator sweep behaved as expected with engine off and the
  transmission physically disengaged.
- Phone E-stop actuated and released the relay audibly.

These stationary commissioning observations do not themselves authorize a
mission or physical movement.

## November 11 outer-perimeter rerun and shutdown

- The production phone-controlled outer-perimeter mission was run with the
  cleaned Teensy firmware and stopped at approximately 380.857 m route
  progress / waypoint 1917.
- The complete evidence archive was copied to Windows and verified at SHA-256
  `5c101e8bdf5adb11e2aa4ae4e132440a70020712708868ebd9879fee18a491b4`.
- The historical replay is under
  `field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261111_phone_outer_perimeter_replay/`.
  It records 18 grouped interruptions and 22 distinct raw threshold-breach
  episodes. See `REPORT.md` and `safety_condition_loss_episodes.csv` there.
- Immediately before shutdown, Tractor01, GitHub, and the Windows checkout were
  clean on `main` at `e4c7f73`. Tractor01 was then shut down.
- Repository work prepared after shutdown has not been pulled to Tractor01.
  Reconfirm commit identity and a clean tree before the next field session.
- The continuous battery-voltage logger is a repository candidate only. It is
  **DRAFT - UNTESTED IN THE FIELD**, has not been installed, and has not changed
  any Tractor01 service.

## Prepared post-run collection change â€” not deployed

Local Windows work prepared on 2026-11-14 adds a general post-run evidence
collector and connects it to the outer-perimeter launcher's exit handler. The
candidate assigns the field and Pure Pursuit CSVs one shared run timestamp,
records their exact paths in a JSON run manifest, stops the logger before
collection, and creates an internally and externally hashed archive that
includes applicable `/var/log/pilog` evidence. The dashboard waits for the
collector and displays a clear pass or failure result.

On 2026-11-16, the prepared change passed 133 software tests, 10 arbitrator
fault simulations, and package verification. It is being synchronized through
GitHub to Tractor01 with this revision. No service restart, installation, or
live stationary collection validation is included. Automatic evidence collection
remains DRAFT - UNTESTED IN THE FIELD; verify collection manually until a
separately approved stationary validation succeeds.

## Historical checkpoints (dates matter)

The following entries preserve what was known at each checkpoint. Their temporary
service states and uninstalled labels do not override the current runtime above.

## ISM330DHCX observation logger â€” manual capture completed November 17

`tractor_rpi/testing/imu/ism330dhcx_field_logger_20261116.py` and its adjacent
README provide a standalone foreground IMU/GNSS recording experiment. It is
an observation-only logger, separately stationary-tested and manually exercised
as recorded below. It changes no production control code,
serial ownership, services, or watchdogs. The logger configures only the IMU on
I2C bus 1 at 0x6b and exclusively receives localhost GPS UDP 6009; do not run the
existing field logger concurrently. It logs under `/home/al/field_logs/imu/`
with per-run calibration, raw/scaled samples, GPS source/arrival ages, relative
yaw and once-anchored compass comparison, exact commit metadata and SHA-256
checksums. Stopping the logger does not send Pause or stop the tractor.

The original observation logger passed stationary validation on November 16 and
recorded the approved November 17 manual run. Capture:
`/home/al/field_logs/imu/imu_20261117T161449_639816Z`, 154,769 rows, logger commit
`d18cc6088916460aaeb7bc244f662a9aad66868e`. All original hashes and the independent
Windows copy were verified. Raw originals remain on Tractor01; local raw copies
under site `runs/20261117_imu_manual/` remain git-ignored. Replay and analysis are
in `analysis/20261117_imu_manual_replay/` and `analysis/20261117_imu_manual_analysis/`.
Those results validate only that observation experiment, not navigation fusion
or a degraded-motion policy. The newly prepared combined producer below is a
different, field-untested program.

## November 16 boot regression â€” repaired and reboot checked

Two inspected boots started the disabled legacy `teensy-bridge.service` while
both enabled production arbitrators remained inactive. The enabled installed
`tractor-startup-preflight.service` still requires the retired bridge, and its
October wrapper waits for retired `tractor-wifi-control.service` and selects
obsolete preflight/firmware defaults. See the evidence/report under
`field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261116_legacy_bridge_boot_investigation/`.

Al approved and installed the repair on November 16. Backup:
`/var/backups/tractor-startup-repair-20261116T201755Z`. The legacy bridge is now
masked/inactive. A reboot verified both production arbitrators active and the
RPi arbitrator as sole `/dev/teensy` owner. The migrated startup preflight uses
`run_startup_phone_preflight_20261116.sh`; it initially failed GPS convergence
checks rather than falsely passing. Al supplied a complete canonical preflight
PASS on November 17 with RTK Fixed, fixed/valid heading, baseline 1.0509 m,
actual Pause, zero steering PWM, neutral 2836 and exact v5 firmware. Do not
unmask the old bridge. Preserve the existing heading ExecStartPre/readback hook.
Do not infer a later boot's health from this record; verify current-boot state.

## November 17 combined pose-producer candidate â€” NOT installed

`tractor_rpi/calc-publish-position-20261117.py` is prepared for a separately
approved November 18 stationary check and manual data-flow run. Windows and
GitHub are synchronized at the end of preparation; Tractor01 is deliberately
NOT pulled or changed on November 17. Read
`tractor_rpi/setup/CALC_PUBLISH_POSITION_20261117.md` before proposing deployment.

The candidate uses the agreed background readers/main-loop ingestion split,
retains raw GNSS on the same localhost UDP 6002/6009/6010/6013 at 20 Hz, omits Pi
Wi-Fi polling, and records IMU, encoder and non-authoritative shadow-pose evidence
under `/home/al/field_logs/position/`. Raw position/fix/heading fields are never
replaced by the experiment. Wheel signs are operator-confirmed, but scales and
the approximately 7% left/right difference remain unverified. USB serial IDs
are used instead of assuming ttyACM numbers or unapplied udev aliases.

The optional service drop-in is only a prepared field-test override of the
existing `rtcm-server.service`, under `/run/systemd/system` for the current boot
only. It preserves the heading startup hook, requires engine-off stationary
calibration and disables automatic restart. Reboot clears the override; close
and verify evidence before ending the field session. It has NOT been installed.
Do not run both GPS owners
or two IMU acquisition programs concurrently. Installation, restart, stationary
validation, manual movement and blades remain separate approvals. No 3 m/30 s
continuation policy or safety watchdog change is included.

## November 18 field recovery and consolidation candidate

Al supplied a failed five-minute preflight with RTK position Float and Heading
Float, fresh corrections and adequate satellites. After one operator-executed
restart of the existing `rtcm-server.service`, the full preflight passed:
position RTK Fixed, Heading Fixed in 100% of samples, baseline 1.1472 m,
Heading accuracy 0.514 degrees, 29 Heading satellites, actual Pause and neutral
2836. This establishes recovery after restart, not an isolated root cause.
No replacement producer was installed during that recovery.

Al subsequently approved local implementation of the consolidated startup,
continuous recorder and preflight design. Al installed it November 18 with backup
`/var/backups/tractor-consolidation-20261118T181841Z` and began stationary checks.
It remains **DRAFT â€” STATIONARY VALIDATION INCOMPLETE; NOT MOTION VALIDATED**.
Read `tractor_rpi/setup/CONSOLIDATED_STARTUP_REVIEW.md` before proceeding.
Installed canonical service names are
`calc-publish-position.service`, `tractor-teensy-bridge.service` (same existing
command-selection implementation) and `tractor-telemetry-recorder.service`.
Old production names would become aliases; the retired `teensy-bridge.service`
must remain masked. The installer initially stopped phone control through its
bridge dependency; Al explicitly started it again and confirmed reconnection.

Candidate storage is `/home/al/field_logs/YYYY-MM-DD/telemetry_<UTC>/`; the recorder
starts at boot, owns UDP 6009, and supplies observations to canonical
`tractor_rpi/tractor_preflight.py` through local IPC. Do not start old private
field loggers or use the old UDP-binding preflight concurrently after deployment.
Frozen mission packages are not yet migrated and must not be launched unchanged
with the new boot recorder. No new controller, firmware or motion policy is included.

### Left encoder recovery in progress

The new position service repeatedly exited after five seconds with no left encoder
serial data, causing unwanted GPS reconfiguration on each automatic restart. The
recorder and right encoder/IMU were active. A follow-up source correction reports
silence as stale encoder health while keeping GNSS acquisition running; it is not
yet pulled/validated on Tractor01. Al stopped startup-preflight, position, phone and bridge
services and physically disconnected the main Teensy 4.1 (serial 16883790).
Recorder was left running. Do not restart the control stack or reboot until the
left encoder firmware is restored, output verified and main controller reconnected.

Left board is operator-confirmed Teensy 3.1/3.2, USB serial 5879620, physical USB
location observed 2-2.3. Its port changed from ttyACM4 to ttyACM0 after programming
without moving cables; resolve identity, never assume a fixed ttyACM index.
Al built and uploaded Blink with the left Program button, then successfully
uploaded changed double-flash Blink WITHOUT a button press while the 4.1 remained
disconnected. This establishes upload from responsive Blink, not firmware loss or
recovery from hung I2C code. Al then successfully uploaded the actual left-encoder
source without a button press and supplied five seconds of valid ENC,L data at
10 Hz with no ERR lines. Raw parked jitter was approximately +/-4 ticks per 100 ms.
The follow-up startup check permits bounded jitter (8 ticks per 100 ms, scaled by
actual sample interval), while still requiring fresh valid wheels, stationary GNSS,
Pause/neutral and the established IMU checks. All raw ticks remain recorded;
there is no wheel-distance calibration or motion-authority change. 247 software
regressions passed; live validation of these two producer corrections is pending.

Project `tractor_rpi/testing/encoders/left_teensy32/` contains preserved left
encoder source and separate Blink environments. Automatic upload refuses any
other connected Teensy; keep 4.1 disconnected for `left_encoder_auto` restore.
No left-encoder calculation, scale, filter or I2C logic was changed. Future
targeted reboot/USB isolation with both Teensys connected is not implemented.

### Later November 18 stationary preflight

After reconnecting the control Teensy, pulling a5afdf8 and starting the four
services, Al supplied a report with recorder error=None/losses=0, both encoder
streams near 10 Hz, but both GNSS solutions Float. A further position-service
restart did not immediately recover Fixed. A later 60-second preflight showed
position RTK Fixed, gyro bias calibrated=True, Heading still Float and no heading
anchor. No field movement is established by these reports.

That later report exposed a preflight timestamp race: freshness was assessed
against a time saved before fetching the observation windows, so newly arriving
records could appear future-dated. Source correction assesses age after fetching
the windows; 34 focused tests passed, including an observation-arrives-during-query
case. Pulling this preflight-only correction requires no service restart and does
not resolve the remaining genuine Heading Float/alignment failure.

### Approximately 15:12 November 18: post-reboot full PASS after base restart

Al restarted the external RTK base service, then supplied a full canonical
preflight PASS saved as
`/home/al/field_logs/2026-11-18/preflight_151148_057129.txt`.
Position RTK Fixed; Heading carrier Fixed in 100% of snapshots; baseline 1.2335 m;
Heading accuracy 0.466 degrees; 31 Heading satellites used; correction age 1.40 s.
Gyro calibration/alignment and both encoders passed (50 records/5 s each), actual
Pause/neutral 2836 and commissioned v5 firmware passed. Recorder session
`723efd1adc3e47048616d5197fb40e07`, current segment
`/home/al/field_logs/2026-11-18/telemetry_201128_507836Z`, error=None/losses=0,
approximately 32.8 GB free. Recorder rotates segments automatically; retain the
whole relevant daily session, not only this last directory.

This establishes eventual post-reboot readiness after intervention, not unattended
boot reliability. Left encoder had required USB power-cycling after reboot without
reflashing; its existing firmware resumed output. GNSS recovery followed the base
restart, but root cause is not isolated. Al reports the tractor remained unmoved;
the changing reported Fixed baseline remains an analysis question. No manual
engine start or field movement is established by this PASS alone.

### Second cold-start left-encoder isolation

Al reproduced left-encoder silence after another clean shutdown/ten-second Pi
power removal with cables left connected. Kernel enumeration was normal: serial
5879620 at USB 2-2.3 around 4.7 s, ttyACM4 by 8.1 s, producer startup around 30 s.
No USB disconnect/reset/enumeration error was found in the uploaded boot capture.
Linux cdc_acm interface unbind/rebind did not restore serial output.

With producer stopped and board still powered, guarded USB-device deauthorization
and reauthorization (2-2.3/authorized: 0, wait two seconds, 1) DID restore 10 Hz
ENC,L output. Device clock resumed around 763312 ms rather than zero, supporting
recovery without whole-MCU reset or reflashing. See
`obsidian_vault/02-testing/20261118-left-encoder-boot-investigation.md`.
No automatic startup recovery has been implemented. At this checkpoint the
position producer is still stopped; bridge/phone/recorder were left running.

## November 19 manual sensor run â€” collected and replayed

Al recovered the silent left encoder with guarded USB reauthorization, started
the producer and supplied a full canonical preflight PASS (10:57 EST). He reported
engine running at 11:01 after two start attempts, then CW/CCW squares and hard
turns with approximately ten-second pauses; parked/off/Pause around 11:14.
This establishes one manual capture, not reliable unattended boot or Auto fusion.

Three closed telemetry segments covering preparation and the drive were copied
to Windows. Archive SHA-256 and all inner manifests independently verified;
originals remain on Tractor01. Raw copy is ignored under site
`runs/20261119_manual/`; derived replay is
`analysis/20261119_manual_sensor_replay/`. See
`obsidian_vault/02-testing/20261119-manual-imu-gps-encoder-run.md` for provenance,
operator markers and initial stream-continuity observations. Encoder scale and
turn-clearance analysis remain pending. No control policy was changed.
