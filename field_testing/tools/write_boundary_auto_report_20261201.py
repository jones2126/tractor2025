"""2026-12-01: human review of exact recorded Auto interruptions and recovery."""
from pathlib import Path
import json,hashlib,re
from analyze_boundary_auto_20261201 import OUT,ROOT

def main():
    data=json.loads((OUT/'analysis.json').read_text())
    modes=['# Accepted handheld mode selections — December 1, Eastern','',
        'Phone-server mode_transition records; guarded Pause/Auto/Manual requests. '
        'These confirm accepted mode selections, not immediate actuator motion.','',
        '| Time Eastern | From | To | Server reason |','|---|---|---|---|']
    for r in data['phone_mode_changes']:modes.append(f"| {r['time'][11:23]} | {r['from_mode']} | {r['to_mode']} | {r['reason']} |")
    modes+=['','Snapshot/controller times can differ by one or two 50 ms scheduler '
            'cycles from server acceptance. Auto requests after the final stop '
            'did not result in actual Auto output. See REPORT.md.','']
    (OUT/'MODE_SELECTIONS.md').write_text('\n'.join(modes),encoding='utf-8')
    lines=['# December 1 boundary Auto mission — stop and recovery review','',
        'Open **replay_20261201_boundary_auto.html** locally. All times Eastern. '
        'No runtime code or stop policy changed during this analysis.','',
        '## Evidence','',
        'Downloaded archive 130,774,783 bytes; SHA256 '
        '`43ef4e1f83d5bd39a52b064e8ed2511259ee26f6f114960c265a64815277f6b0` '
        'matches downloaded sidecar and the Pi-reported hash. All 121 daily input '
        'file hashes and all eight segment manifests independently verified. Six '
        'phone logs included. Raw extraction is ignored by Git and preserved.','',
        'Replay window 14:30–14:48, including controller startup, Auto, attempted '
        'recoveries and Manual return. Controller existed 14:33:00.637–14:47:31.369. '
        'Authoritative first Auto output was 14:33:30.811; final was stopped at '
        '14:39:10.017. Route progress froze at 264.366 m of approximately690 m '
        '(about38.3%). Pure Pursuit proposal logs continue while actual output is '
        'Pause or Manual: `driving=True` in that CSV means proposals sent, not '
        'actuator authority. Actual mode comes from bridge status.','',
        '## Four actual Auto safety stops','',
        '| Stop Eastern | Cause at loss | Heading quality | Frozen progress m |',
        '|---|---|---|---:|']
    for r in data['actual_auto_interruptions']:
        lines.append(f"| {r['time'][11:23]} | Position {r['fix']} | {'Healthy' if r['heading_healthy'] else 'Degraded; IMU assistance active'} | {float(r['progress']):.3f} |")
    lines+=['','All four had fresh phone intent. No actuator or phone-communication '
        'fault is identified as their initiating cause. The bridge reports the '
        'generic reason “Phase1 pose unavailable or assisted-heading5s limit”; '
        'that message alone does not mean the five-second timer expired. The '
        'first three were position loss with healthy GNSS heading. The fourth '
        'lost position while heading assistance was only about1.6s old. Health '
        'fields gps_fresh and heading_valid_fixed are also aliased to combined '
        'pose support in Phase1; they are not three independent sensor failures.','',
        '## Successful recovery cycles and the premature retry','',
        '| Original stop | Phone Pause accepted | Phone Auto accepted | Actual Auto output resumed |',
        '|---|---|---|---|',
        '| 14:34:49.488 | 14:35:21.691 | 14:35:26.908 | 14:35:27.012 |',
        '| 14:36:12.611 | 14:36:19.777 | 14:36:22.106 | 14:36:22.216 |',
        '| 14:36:45.727 | 14:36:52.435 | 14:36:53.952 | Did not resume: controller settling |',
        '| Same stop, second attempt | 14:37:02.901 | 14:37:06.040 | 14:37:06.082 |','',
        'For the premature retry, controller health became supported at '
        '14:36:49.124 and its five-second stability check completed14:36:54.132. '
        'The Auto request was about0.18s early. Bridge latched “Auto requested '
        'while mission is not running” at14:36:54.019. This explains why a second '
        'Pause→Auto cycle was needed. Waiting for READY before Auto avoids this '
        'specific race; it was not a new RTK outage.','',
        '## Why the final stop would not clear','',
        '1. Heading became degraded at14:39:08.319. The tractor used IMU heading '
        'while position remained Fixed. At14:39:09.918 position became unhealthy '
        '(RTK Float), producing actual Pause at14:39:10.017.','',
        '2. Position briefly recovered at14:39:10.118, but heading was still '
        'degraded. At14:39:13.369 the producer reported assistance elapsed5.050s '
        'and unsupported pose. Pause→Auto attempts at14:39:22.434, '
        '14:39:34.012,14:39:57.968,14:40:35.683 and14:40:54.653 could not '
        'restore supported navigation. From14:39:35.119 RTK position was also '
        'unhealthy again. Toggling modes cannot clear missing sensor support.','',
        '3. Heading had a healthy interval14:41:24.769–14:41:31.718 while '
        'position remained unhealthy. Both were healthy together only at '
        '14:41:42.118, and controller stability completed14:41:47.162. By then '
        'Manual relocation had moved the tractor beyond the controller’s allowed '
        'forward reacquisition window. Frozen progress remained264.366m.','',
        '4. At14:41:47.2, the closest point inside the configured next2m window '
        'was about11.51m away. The tractor was about0.08m from a later same-phase '
        'point, approximately13.58m ahead of frozen progress. The controller '
        'correctly refused the configured window. A5m window (the older boundary '
        'launcher’s value) would still leave the nearest allowed point8.57m away '
        'and would not clear this case. A30m hypothetical window finds candidates, '
        'but would skip route distance and is not approval to widen it near obstacles.','',
        '5. The later Auto request at14:42:46.739 was refused at14:42:46.820 '
        'with “inside_route_corridor”. The position was then about35.23m from '
        'the permitted2m forward window. The controller also reported '
        'reacquisition BLOCKED. This late refusal was not an ongoing RTK-Fix loss. '
        'The existing corridor uses the legacy lookahead lateral-error measure, '
        'so distinguish it from the new route-distance CTE.','',
        '## Could the operator have continued?','',
        'For the first three stops, one stopped Pause acknowledgement followed '
        'by Auto after healthy/stable controller readiness was the intended '
        'recovery. Manual was not required. Supervisor stops are latched, so '
        'simply leaving Auto selected does not clear them. Dashboard “clear '
        'software Pause” only clears dashboard Pause; it cannot clear a bridge '
        'latch, RTK loss, expired heading budget or blocked route geometry.','',
        'During the final unsupported interval, no alternative button sequence '
        'could authorize Auto under the agreed policy. If sensor health recovers '
        'while the tractor remains within the allowed forward reacquisition '
        'region and heading tolerance, stopped Pause→Auto can work. We cannot '
        'assert GNSS would have recovered at the original location without '
        'relocation. After Manual relocation beyond the window, a safe operator '
        'reposition back into an eligible same-phase region with the correct '
        'heading, or an explicitly reviewed resume point/package, is needed. '
        'Repeated toggles alone cannot satisfy that geometry. Do not force '
        'recovery by widening windows or restarting from waypoint0 at a different '
        'location. Returning to parking was a reasonable outcome.','',
        'See MODE_SELECTIONS.md for **all30 accepted mode transitions**, including '
        'short Manual selections and unsuccessful Auto attempts.','',
        '## Auto CTE and actual IMU assistance','',
        '| Actual positive Auto output, supported pose | Samples | Median CTE m | P95 m | Maximum m |',
        '|---|---:|---:|---:|---:|']
    for source,v in data['cte_by_heading_source'].items():
        lines.append(f"| {source} | {v['n']} | {v['median']:.3f} | {v['p95']:.3f} | {v['maximum']:.3f} |")
    lines+=['','The IMU subset has only88 rows (roughly4.4s at20Hz) across three '
        'short intervals, not independent trials or proof of full5s performance. '
        'Manual-return and held/Pause rows are excluded. Selected command changes '
        'from1.0 to0.5m/s about0.1s after each source transition; six joined rows '
        'still show1.0m/s at transition and82 show0.5m/s. This is recorded pipeline '
        'latency, not instantaneous physical deceleration. The dataset does not '
        'test an actual moving5s timeout because RTK loss stopped Auto earlier.','',
        'Route CTE is distance of the controller’s configured position reference '
        'to its active polyline, not surveyed whole-vehicle/deck clearance. In this '
        'controller run configured GPS offsets default to0, so it uses the GNSS '
        'position reference. Legacy abs(yt) is lookahead lateral offset. A large '
        'CTE during Manual return is not Auto tracking failure.','',
        '## Replay and verification limits','',
        '100ms display bins; exact phone/bridge/controller times in analysis.json. '
        'Phone mode timestamps are server acceptance, not unsynchronized phone '
        'screen clock. Status and source data can differ by50–100ms scheduling. '
        'The proposed/current heading, source quality, selected outputs and '
        'actuator feedback are separate fields. Reconstruction of reacquisition '
        'uses actual projection code, logged progress/position, route and audit. '
        'Larger windows are labeled counterfactual and not motion permission. '
        'The final KeyboardInterrupt traceback is the operator’s Ctrl+C shutdown '
        'after logs closed; it did not cause the14:39 stop.','']
    report='\n'.join(lines)
    report=re.sub(r'\b(at|from|completed|about|within|elapsed|approximately|and|only|all)(?=\d)',r'\1 ',report)
    report=re.sub(r'(?<=\d)(?=(?:m|s|rows)\b)',' ',report)
    report=report.replace('Phase1','Phase 1').replace('assisted-heading5','assisted-heading 5')
    (OUT/'REPORT.md').write_text(report,encoding='utf-8')
    (OUT/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(OUT.iterdir()) if p.is_file() and p.name!='SHA256SUMS'))

if __name__=='__main__':main()
