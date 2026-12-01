"""2026-11-30: source-clock table around the 14:33:25 delayed heading anchor."""
from pathlib import Path
import bisect
import datetime as dt
import hashlib
import json

BASE=Path('field_testing/sites/62_Collins_multi_boundary_20260915')
ROOT=BASE/'runs/20261130_manual/2026-11-30'
OUT=BASE/'analysis/20261130_heading_readiness/anchor_timing_detail'

def local(u):return dt.datetime.fromisoformat(u).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')

def main():
    streams={c:[] for c in ('imu','pose','events')}
    for channel in streams:
        for path in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
            for line in path.open():
                r=json.loads(line);p=r['payload'];u=p.get('utc',r['utc'])
                if '2026-11-30T19:33:22'<=u<='2026-11-30T19:33:27':
                    streams[channel].append((p.get('monotonic_s',p.get('mono',r['monotonic_s'])),p,u))
        streams[channel].sort(key=lambda r:r[0])
    imu=streams['imu'];it=[r[0] for r in imu]
    anchors=[r for r in streams['events'] if r[1].get('event')=='shadow_heading_anchor']
    at=[r[0] for r in anchors]
    def previous(rows,times,t):
        i=bisect.bisect_right(times,t)-1
        return rows[i] if i>=0 else None
    rows=[]
    for t,p,u in streams['pose']:
        if not '2026-11-30T19:33:25.5'<=u<='2026-11-30T19:33:26.35':continue
        im=previous(imu,it,t);a=previous(anchors,at,t);q=p['pose']['quality']
        assert im and t-im[0]<.03
        rows.append(dict(time_eastern=local(u),monotonic_s=t,gnss_heading_deg=p['navigation']['heading_deg'],
            predicted_imu_heading_deg=p['pose']['heading_deg'],
            clockwise_rate_dps=-im[1]['gyro_z_corrected_dps'],
            correction_age_s=p['pose']['heading_anchor_age_s'],gnss_measurement_age_s=q['heading_age_s'],
            position_fixed=q['position_healthy'],heading_healthy=q['heading_healthy'],
            last_correction_heading_deg=a[1]['heading_deg'] if a else None,
            imu_sample_age_ms=(t-im[0])*1000))
    # UTC conversion for an event uses the nearby producer clock pair; recorder
    # UTC marks receipt and is delayed, so it is retained separately.
    details=[]
    for t,p,receipt in anchors:
        if not rows[0]['monotonic_s']<=t<=rows[-1]['monotonic_s']:continue
        nearby=min(streams['pose'],key=lambda r:abs(r[0]-t))
        estimated=dt.datetime.fromisoformat(nearby[2])+dt.timedelta(seconds=t-nearby[0])
        source_im=next((r for r in imu if r[1].get('gnss_relposned_timestamp')==p['gnss_heading_timestamp']),None)
        source_time=source_im[0]-source_im[1]['gnss_heading_age_s'] if source_im else None
        source_sample=previous(imu,it,source_time) if source_time is not None else None
        apply_sample=previous(imu,it,t)
        details.append(dict(application_eastern_approx=local(estimated.isoformat()),
            recorder_receipt_eastern=local(receipt),measurement_eastern=local(p['gnss_heading_timestamp']),
            heading_deg=p['heading_deg'],measurement_age_when_applied_s=t-source_time if source_time is not None else None,
            imu_clockwise_rotation_since_measurement_deg=source_sample[1]['relative_yaw_ccw_deg']-apply_sample[1]['relative_yaw_ccw_deg'] if source_sample and apply_sample else None))
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'table.json').write_text(json.dumps(dict(pose_rows=rows,correction_events=details),indent=2)+'\n')
    lines=['# Delayed heading correction: November 30, 2026','',
        'All times Eastern. Predicted IMU heading is the actual recorded service '
        'prediction, including its GNSS corrections, not a continuously frozen '
        'outage simulation. Clockwise turn rate is the bias-corrected IMU rate '
        'with its sign changed to compass convention.','',
        '| Time | GNSS ° | IMU prediction ° | CW rate °/s | Correction age s | GNSS age s | RTK Fixed |',
        '|---|---:|---:|---:|---:|---:|---|']
    for r in rows:
        lines.append(f"| {r['time_eastern'][11:23]} | {r['gnss_heading_deg']:.2f} | {r['predicted_imu_heading_deg']:.2f} | {r['clockwise_rate_dps']:.2f} | {r['correction_age_s']:.3f} | {r['gnss_measurement_age_s']:.3f} | {'Yes' if r['position_fixed'] else 'No'} |")
    lines+=['','## Correction events','',
        '| Approx. application time | GNSS observation time | Heading ° | Age when applied s | IMU rotation over delay ° |',
        '|---|---|---:|---:|---:|']
    for r in details:
        age=r['measurement_age_when_applied_s'];rotation=r['imu_clockwise_rotation_since_measurement_deg']
        lines.append(f"| {r['application_eastern_approx'][11:23]} | {r['measurement_eastern'][11:23]} | {r['heading_deg']:.2f} | {age:.3f} | {rotation:.2f} |")
    lines+=['','Correction age measures time since the software applied an anchor. '
        'GNSS age measures time since the latest decoded heading observation. '
        'Neither is a hardware-synchronized satellite measurement epoch. The '
        'approximately 0.190-second delay runs from GNSS decode around 25.734 '
        'to correction application around 25.924, not recorder receipt time. '
        'The 7.16° figure is integrated IMU rotation over that delay.','',
        'Before 25.924, GNSS heading is healthy but RTK position is not healthy, '
        'which prevents normal re-anchoring. At position recovery the service '
        'can apply a heading that was decoded earlier. Inspect the next rows '
        'to see the correction age reset and resulting prediction changes. '
        'A prediction jump on re-anchoring is a software correction, not '
        'instantaneous physical rotation.','',
        'Source: original pose/IMU/anchor events from the verified November 30 '
        'capture. IMU joins use preceding source samples <=30 ms old. Event '
        'application UTC is approximate, derived from nearby producer monotonic/UTC '
        'pairs; receipt timestamps are stored separately in table.json.','']
    (OUT/'TABLE.md').write_text('\n'.join(lines),encoding='utf-8')
    (OUT/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(OUT.iterdir()) if p.name!='SHA256SUMS'))
    print(json.dumps(dict(pose_rows=rows,correction_events=details),indent=2))

if __name__=='__main__':main()
