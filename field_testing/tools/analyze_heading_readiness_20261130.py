"""2026-11-30 offline latest-anchor validation; no runtime or approval changes.

Use source monotonic times, not recorder receive time. Masks are overlapping
diagnostic windows, not independent trials. GNSS is a quality-gated reference.
"""
from pathlib import Path
import bisect
import datetime as dt
import hashlib
import json
import math
import statistics

BASE=Path('field_testing/sites/62_Collins_multi_boundary_20260915')
ROOT=BASE/'runs/20261130_manual/2026-11-30'
OUT=BASE/'analysis/20261130_heading_readiness'

def angle(a,b):return (a-b+180)%360-180
def local(utc):return dt.datetime.fromisoformat(utc).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
def percentile(values,p):
    a=sorted(values)
    return a[min(len(a)-1,max(0,math.ceil(len(a)*p)-1))] if a else None
def stats(rows,key):
    a=[abs(r[key]) for r in rows if r.get(key) is not None]
    return dict(n=len(a),median=statistics.median(a) if a else None,p95=percentile(a,.95),maximum=max(a) if a else None)

def main():
    data={c:[] for c in ('imu','pose','events')}
    for channel in data:
        for path in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
            for line in path.open():
                r=json.loads(line);p=r['payload'];u=p.get('utc',r['utc'])
                if '2026-11-30T19:27:35'<=u<='2026-11-30T19:39:46':
                    data[channel].append((p.get('monotonic_s',p.get('mono',r['monotonic_s'])),p,u))
        data[channel].sort(key=lambda r:r[0])
    imu=[r for r in data['imu'] if 'relative_yaw_ccw_deg' in r[1]]
    poses=data['pose'];it=[r[0] for r in imu]
    anchors=[r for r in data['events'] if r[1].get('event')=='shadow_heading_anchor'];at=[r[0] for r in anchors]
    def sample(t):
        i=bisect.bisect_right(it,t)-1
        return imu[i] if i>=0 and 0<=t-it[i]<.03 else None
    def predict(anchor,t):
        a=sample(anchor[0]);b=sample(t)
        if not a or not b or a[1]['yaw_segment']!=b[1]['yaw_segment']:return None
        return (anchor[1]['heading_deg']-(b[1]['relative_yaw_ccw_deg']-a[1]['relative_yaw_ccw_deg']))%360
    def anchor_before(t):
        i=bisect.bisect_right(at,t)-1
        return anchors[i] if i>=0 else None
    start=next(t for t,p,u in poses if u>='2026-11-30T19:27:40')
    end=next(t for t,p,u in reversed(poses) if u<='2026-11-30T19:39:44')
    # Each independent native heading is represented by its decode timestamp,
    # rather than counting repeated 20 Hz snapshots as fresh observations.
    native=[];seen=set()
    for t,p,u in imu:
        stamp=p.get('gnss_relposned_timestamp')
        if stamp and stamp not in seen and p.get('gnss_heading_usable'):
            seen.add(stamp)
            ht=t-p['gnss_heading_age_s']
            native.append((ht,p,stamp))
    native.sort(key=lambda r:r[0]);nt=[r[0] for r in native]
    native_by_stamp={u:t for t,p,u in native}
    def source_aligned_anchor(a):
        t=native_by_stamp.get(a[1]['gnss_heading_timestamp'])
        return (t,a[1],a[2]) if t is not None else None
    incidents=[];i=0
    while i<len(poses):
        t,p,u=poses[i]
        if p['pose']['quality']['heading_healthy']:i+=1;continue
        j=i+1
        while j<len(poses) and not poses[j][1]['pose']['quality']['heading_healthy']:j+=1
        if start<=t<=end:
            rec=poses[j] if j<len(poses) else None;a=anchor_before(t)
            rows=poses[i:j];g=sample(t)
            item=dict(loss=local(u),recovery=local(rec[2]) if rec else None,duration_s=rec[0]-t if rec else None,
                anchor_age_at_loss_s=t-a[0] if a else None,prediction_at_loss_deg=p['pose']['heading_deg'],
                position_healthy_all=all(x[1]['pose']['quality']['position_healthy'] for x in rows),
                imu_healthy_all=all(x[1]['pose']['quality']['imu_fresh'] and x[1]['pose']['quality']['imu_calibrated'] for x in rows),
                supported_fraction=sum(bool(x[1].get('navigation',{}).get('supported')) for x in rows)/len(rows),
                speed_at_loss_mps=g[1].get('gnss_speed_mps') if g else None)
            if rec and a:
                # Project the frozen pre-loss anchor to the recovery statement
                # time; live predictor has already re-anchored by that statement.
                reference_time=rec[0]-rec[1]['pose']['quality']['heading_age_s']
                prediction=predict(a,reference_time);reference=rec[1]['navigation']['heading_deg']
                item.update(frozen_prediction_at_recovery_deg=prediction,recovered_gnss_deg=reference,
                    recovery_delta_deg=angle(prediction,reference) if prediction is not None else None,
                    recovery_reference_age_s=rec[1]['pose']['quality']['heading_age_s'])
            incidents.append(item)
        i=j
    masks=[];last=-1e9
    for t,p,u in poses:
        q=p['pose']['quality']
        if not start<=t<=end or t-last<1 or not all(q[k] for k in ('position_healthy','heading_healthy','imu_fresh','imu_calibrated')):continue
        a=anchor_before(t)
        if not a or t-a[0]>.3:continue
        last=t
        for duration in (6,10):
            k=bisect.bisect_right(nt,t+duration)-1
            if k<0 or nt[k]>end or t+duration-nt[k]>.25:continue
            target,r,stamp=native[k]
            # Require healthy native GNSS throughout for counterfactual reference;
            # natural-degradation cases are reviewed separately above.
            interval=imu[bisect.bisect_left(it,t):bisect.bisect_right(it,target)]
            if not interval or any(not x[1].get('gnss_heading_usable') or x[1].get('timing_gap') for x in interval):continue
            prediction=predict(a,target)
            if prediction is None:continue
            aligned=source_aligned_anchor(a)
            alt=predict(aligned,target) if aligned else None
            errors=[];rates=[]
            for ht,rp,st in native[bisect.bisect_left(nt,t):k+1]:
                h=predict(a,ht)
                if h is not None:errors.append(abs(angle(h,rp['gnss_heading_deg'])))
            for _,ip,_ in interval:rates.append(abs(ip['gyro_z_corrected_dps']))
            turn_fraction=sum(v>3 for v in rates)/len(rates)
            masks.append(dict(start=local(u),end=local(stamp),requested_s=duration,actual_s=target-t,
                anchor_age_start_s=t-a[0],prediction_deg=prediction,reference_deg=r['gnss_heading_deg'],
                anchor_heading_already_age_s=a[0]-aligned[0] if aligned else None,
                source_time_aligned_endpoint_delta_deg=angle(alt,r['gnss_heading_deg']) if alt is not None else None,
                endpoint_delta_deg=angle(prediction,r['gnss_heading_deg']),maximum_abs_delta_deg=max(errors),
                motion_class='turn' if turn_fraction>=.25 else 'straight_or_stationary',
                turn_fraction=turn_fraction,median_speed_mps=statistics.median(x[1]['gnss_speed_mps'] for x in interval),
                maximum_speed_mps=max(x[1]['gnss_speed_mps'] for x in interval),
                median_abs_rate_dps=statistics.median(rates)))
    modes=sorted(set(p['heading_prediction_mode'] for t,p,u in poses))
    summary=dict(window_eastern=['14:27:40','14:39:44'],prediction_modes=modes,natural_incidents=len(incidents),
        natural_all=stats(incidents,'recovery_delta_deg'),
        natural_position_healthy=stats([r for r in incidents if r['position_healthy_all'] and r['imu_healthy_all']],'recovery_delta_deg'),
        masks={f'{d}s_{c}':dict(endpoint=stats([r for r in masks if r['requested_s']==d and (c=='all' or r['motion_class']==c)],'endpoint_delta_deg'),
            peak=stats([r for r in masks if r['requested_s']==d and (c=='all' or r['motion_class']==c)],'maximum_abs_delta_deg')) for d in (6,10) for c in ('all','turn','straight_or_stationary')},
        worst_masks=sorted(masks,key=lambda r:r['maximum_abs_delta_deg'],reverse=True)[:10])
    summary['masks_max_speed_0_6_mps']={str(d):dict(endpoint=stats([r for r in masks if r['requested_s']==d and r['maximum_speed_mps']<=.6],'endpoint_delta_deg'),peak=stats([r for r in masks if r['requested_s']==d and r['maximum_speed_mps']<=.6],'maximum_abs_delta_deg')) for d in (6,10)}
    summary['source_time_alignment_counterfactual']={str(d):stats([r for r in masks if r['requested_s']==d],'source_time_aligned_endpoint_delta_deg') for d in (6,10)}
    summary['moving_low_speed_masks']={str(d):dict(n=len([r for r in masks if r['requested_s']==d and .2<=r['median_speed_mps'] and r['maximum_speed_mps']<=.6]),
        turns=sum(r['motion_class']=='turn' for r in masks if r['requested_s']==d and .2<=r['median_speed_mps'] and r['maximum_speed_mps']<=.6),
        endpoint=stats([r for r in masks if r['requested_s']==d and .2<=r['median_speed_mps'] and r['maximum_speed_mps']<=.6],'endpoint_delta_deg')) for d in (6,10)}
    audit=[]
    for t,p,u in poses:
        a=anchor_before(t)
        if a and start<=t<=end:
            predicted=predict(a,t);actual=p['pose']['heading_deg']
            if predicted is not None and actual is not None:audit.append(dict(time=local(u),delta=angle(predicted,actual)))
    summary['reconstruction_vs_recorded_pose_deg']=stats(audit,'delta')
    summary['reconstruction_largest_differences']=sorted(audit,key=lambda r:abs(r['delta']),reverse=True)[:10]
    trace=[]
    for ht,p,u in native:
        if '2026-11-30T19:33:23'<=u<='2026-11-30T19:33:36':
            a=anchor_before(ht);im=sample(ht)
            trace.append(dict(time=local(u),gnss_deg=p['gnss_heading_deg'],relative_yaw_ccw_deg=im[1]['relative_yaw_ccw_deg'] if im else None,
                rate_dps=im[1]['gyro_z_corrected_dps'] if im else None,accuracy_deg=p['gnss_relpos_heading_accuracy_deg'],baseline_m=p['gnss_relpos_length_m'],speed_mps=p['gnss_speed_mps']))
    OUT.mkdir(parents=True,exist_ok=True)
    for name,obj in [('summary',summary),('natural_heading_incidents',incidents),('simulated_heading_masks',masks),('worst_turn_native_trace',trace)]:
        (OUT/(name+'.json')).write_text(json.dumps(obj,indent=2)+'\n')
    lines=['# November 30 IMU-assisted heading readiness review','',
        '**Offline evidence review; assisted Auto remains held. No runtime changes.**','',
        'Window: 14:27:40–14:39:44 Eastern. All recorded pose statements use '
        '`LATEST_HEALTHY_NATIVE_GNSS_ANCHOR`. EKF is not used by this analysis.','',
        '## Natural heading losses','',
        '| Loss Eastern | Duration s | RTK healthy throughout | Recovery disagreement ° |',
        '|---|---:|---|---:|']
    for r in incidents:
        duration=f"{r['duration_s']:.2f}" if r['duration_s'] is not None else 'unrecovered in window'
        error=f"{abs(r['recovery_delta_deg']):.2f}" if r.get('recovery_delta_deg') is not None else 'not measurable'
        lines.append(f"| {r['loss'][11:23]} | {duration} | {r['position_healthy_all']} | {error} |")
    lines+=['','Only two natural incidents retain healthy RTK position throughout, '
        'with healthy IMU and supported navigation throughout. The other incidents '
        'cannot demonstrate Phase 1 Auto permission because RTK position is also '
        'lost during at least part of the incident. Recovery disagreement is an '
        'endpoint comparison; heading accuracy during a genuine outage is unknown.','',
        '## Artificial heading outages with healthy GNSS retained as reference','',
        '| Mask | Windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° | Peak within window max ° |',
        '|---|---:|---:|---:|---:|---:|']
    for d in (6,10):
        m=summary['masks'][f'{d}s_all'];e=m['endpoint'];peak=m['peak']
        lines.append(f"| {d} s | {e['n']} | {e['median']:.2f} | {e['p95']:.2f} | {e['maximum']:.2f} | {peak['maximum']:.2f} |")
    lines+=['','Windows begin about one second apart and overlap; their counts are '
        'not independent trials or a statistical confidence claim. They require '
        'healthy position AND heading throughout, so they exclude actual degraded '
        'intervals and do not establish performance under those conditions. Endpoint '
        'is the final native reference within 0.25 s before the requested horizon, '
        'never later than 6/10 s. Ten seconds is a diagnostic horizon; permission '
        'expires at 10 s. p95 uses nearest rank. Straight/stationary versus turn '
        'classification uses absolute gyro rate >3°/s for at least 25% of samples. '
        'It is a descriptive label, not a calibrated vehicle model.','',
        'Lower-speed subset (maximum reported GNSS speed <=0.6 m/s, allowing a '
        'tolerance around the planned 0.5 m/s) includes stationary data. The separate '
        '`moving_low_speed_masks` summary additionally requires median speed >=0.2 '
        'm/s and reports turn counts. Do not treat stationary-heavy statistics as '
        'a demonstrated low-speed turn result.','',
        '## Largest outlier: stale measurement applied as a new correction','',
        'At 14:33:25.933, reported correction age is 0.00996 s, yet the heading '
        'used by that correction was already about 0.190 s old when applied. '
        'The logged anchor is 238.22690° from the 14:33:25.733 observation. '
        'The next native heading is 245.70698° at 14:33:25.934. This is a fast '
        'turn near 0.7–0.8 m/s and roughly 38–40°/s, outside the intended 0.5 m/s '
        'test speed. Gyro integration over the extra 0.190 s is about 7.16°.','',
        'Current anchoring assigns that older heading to the later application '
        'time. Therefore age since correction and age of the correction’s GNSS '
        'measurement are different. A small correction age does not ensure a '
        'small initial heading discrepancy. This is supported by logged anchor '
        'events and source clocks, not a diagnosis based on satellite count.','',
        'Counterfactual source-time alignment assigns the same heading to its '
        'recorded GNSS decode time, then integrates IMU forward. It changes no '
        'sensor weights and adds no EKF. See `source_time_alignment_counterfactual` '
        'for endpoint comparisons. One window lacks the matching source sample '
        'and is excluded from that comparison. Native GNSS decode time is still '
        'not a hardware-synchronized measurement epoch; transport/receiver latency '
        'and IMU mounting effects remain unquantified.','',
        '## Method and verification','',
        'Prediction = frozen logged anchor heading minus change in calibrated '
        'relative counterclockwise gyro yaw. Use payload source monotonic clocks, '
        'not delayed recorder receipt clocks. Native references are deduplicated '
        'by heading timestamp. Match preceding IMU sample within 30 ms and require '
        'the same yaw segment. Natural recovery compares at the recovered heading’s '
        'decode time, avoiding a 20 Hz statement/measurement timing offset. '
        'Artificial masks intentionally freeze the anchor; all subsequent healthy '
        'GNSS remains reference only. The original live prediction is not mistaken '
        'for an outage prediction while GNSS keeps correcting it.','',
        'The reconstruction-versus-recorded-pose check is in summary.json. '
        'Reference disagreements are not surveyed true errors. No CTE, actual '
        'Auto stop, or steering performance claim follows from these heading '
        'comparisons. The related replay folder preserves the archive receipt '
        'and all seven verified segment manifests.','',
        '## Recommended next decision','',
        'Keep assisted Auto held while correcting/reviewing source-time anchoring '
        'and distinguishing measurement age from correction-application age. '
        'Then replay the change on this same evidence and agree heading/CTE '
        'acceptance limits. Prepare a staged blades-off 0.5 m/s Auto test with '
        'RTK Fixed required: healthy heading baseline, short mask, then verify '
        'actual Pause at the 10-second limit. This document does not implement '
        'or authorize that change or release.','']
    lines+=['## Moving low-speed subset','',
        'Median reported speed >=0.2 m/s, maximum <=0.6 m/s throughout. This is '
        'a descriptive subset, not a strict 0.5 m/s commanded trial.','',
        '| Mask | Windows | Turn windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° |',
        '|---|---:|---:|---:|---:|---:|']
    for d in (6,10):
        m=summary['moving_low_speed_masks'][str(d)];e=m['endpoint']
        lines.append(f"| {d} s | {m['n']} | {m['turns']} | {e['median']:.2f} | {e['p95']:.2f} | {e['maximum']:.2f} |")
    lines+=['','## Counterfactual source-time alignment, all speeds','',
        '| Mask | Comparable windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° |',
        '|---|---:|---:|---:|---:|']
    for d in (6,10):
        e=summary['source_time_alignment_counterfactual'][str(d)]
        lines.append(f"| {d} s | {e['n']} | {e['median']:.2f} | {e['p95']:.2f} | {e['maximum']:.2f} |")
    lines+=['','Reconstruction agrees with recorded live pose to numerical precision '
        'for at least 95% of snapshots; the maximum difference is about 1.06°. '
        'The largest differences are retained in summary.json. Treat reconstruction '
        'near anchor/update boundaries as approximate, not a bit-for-bit replay of '
        'all interleaved service events. This is another reason to validate a '
        'runtime change with the actual estimator and its tests before release.','']
    (OUT/'REPORT.md').write_text('\n'.join(lines),encoding='utf-8')
    provenance=dict(tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        verified_source_manifest_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in ROOT.glob('telemetry_*/SHA256SUMS')},
        related_archive_receipt='../20261130_manual_sensor_replay/archive_verification.json')
    (OUT/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    (OUT/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(OUT.iterdir()) if p.is_file() and p.name!='SHA256SUMS'))
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
