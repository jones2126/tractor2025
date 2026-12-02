"""2026-12-02: reviewable tables from verified recorded navigation/outputs."""
from pathlib import Path
import json,hashlib
import analyze_assisted_boundary_20261202 as a

def clock(s):return s[11:23] if s else '—'
def f(v,n=3):return '—' if v is None else f'{v:.{n}f}'
def main():
    root,out=a.ROOT,a.OUT;d=json.loads((out/'analysis.json').read_text(encoding='utf-8'))
    poses=[];gps=[]
    for ch,rows in (('pose',poses),('gnss',gps)):
        for p in sorted(root.glob('telemetry_*/'+ch+'.jsonl')):
            for line in p.open(encoding='utf-8'):
                r=json.loads(line);x=r['payload'];t=a.epoch(x.get('utc',r['utc']))
                if d['start_epoch']<=t<=d['end_epoch']:rows.append((t,x.get('navigation',{}) if ch=='pose' else x))
        rows.sort(key=lambda x:x[0])
    gps_at=a.index(gps)
    stop_rows=[]
    for stop in d['actual_auto_stops']:
        t=stop['epoch'];g=gps_at(t)
        recovered=next((z for z,n in poses if z>t and n.get('supported') and n.get('position_confirmed') and n.get('heading_confirmed')),None)
        inc=next((i for i in d['shared_incidents'] if stop['time'] in i['stop_times']),None)
        detail=dict(stop,first_confirmed_recovery=a.local(recovered) if recovered else None,
                    incident_start=inc['start'] if inc else None,
                    raw_quality={k:g.get(k) for k in ('fix_quality','carrier','headValid','relpos_length_m','relpos_heading_accuracy_deg','diff_age','heading_numSV_used')})
        stop_rows.append(detail)
    (out/'stop_details.json').write_text(json.dumps(stop_rows,indent=2)+'\n',encoding='utf-8',newline='\n')
    metrics=d['actual_auto_metrics'];active=[e for e in d['sensor_episodes'] if e['actual_supported_auto_cte']['n']]
    report=['# December 2 assisted-position boundary AUTO review','',
        'Open **replay_20261202_assisted_boundary_auto.html** locally. All times Eastern. No production code, service, route or safety policy was changed during this analysis.','',
        '## Main findings','',
        '- The tractor actually used encoder-assisted position, IMU-assisted heading and both together while AUTO output continued. There are **905 supported positive-AUTO samples, approximately 45.25 s**, across **36 distinct degradation sub-episodes**. These are sample exposures, not independent trials.',
        '- There were **10 actual AUTO-to-Pause interruptions: seven pose-allowance stops, two legacy corridor stops, and one phone-link stop**. Manual/Pause controller proposals are excluded from the AUTO performance statistics.',
        '- First actual AUTO began **12:26:45.367**. Last actual AUTO stopped **13:04:58.990** at approximately **656.385 m of 689.949 m (95.1%)**. Controller progress later reached 662.586 m during non-AUTO activity; that is not additional AUTO completion.',
        '- Both corridor stops had healthy confirmed GNSS. The second occurred with route CTE only **0.292 m**, while the **lookahead lateral-error field exceeded 2 m**. These two measurements must not be treated as the same check.','',
        '## 1. Performance while assistance continued','',
        'Only supported producer pose + actual bridge AUTO_MPS + positive selected speed are included. Values use native pursuit/producer/status data with preceding-only bounded joins; not replay display bins. Raw gyro/encoder freshness remained necessary for position assistance.','',
        '| Pose source | Positive AUTO sample exposure | Median route CTE | P95 route CTE | Maximum route CTE |',
        '|---|---:|---:|---:|---:|']
    labels=dict(GNSS='Confirmed GNSS',POSITION_ASSISTED='Encoder position; GNSS heading',HEADING_ASSISTED='RTK Fixed position; IMU heading',BOTH_ASSISTED='Encoder position + IMU heading')
    for key in ('GNSS','HEADING_ASSISTED','POSITION_ASSISTED','BOTH_ASSISTED'):
        x=metrics[key];c=x['cte'];report.append(f"| {labels[key]} | {x['sample_exposure_s']:.2f} s | {c['median']:.3f} m | {c['p95']:.3f} m | {c['maximum']:.3f} m |")
    report+=['',
        '**Interpretation:** IMU-heading-only CTE retains an RTK Fixed position reference. Encoder-assisted CTE is distance of the estimated position from the route; it is not independent position-error ground truth. The sub-metre values are encouraging tracking evidence, not proof of surveyed accuracy or reliable obstacle clearance. Different route portions/speeds are being compared, so this table does not establish which source is intrinsically more accurate.','',
        '**Speed response:** 866/905 joined assisted samples selected 0.5 m/s; 39 still showed 1.0 m/s in the onset transition, all within 0.096 s of the contiguous degradation episode starting. This is a measured scheduling/join boundary, not evidence of sustained 1 m/s assisted selection. Actual speed did not instantly become 0.5 m/s. Reviewed-scale wheel-speed medians were approximately 0.732 m/s for heading-only, 0.868 for position-only and 0.619 for both. Brief healthy intervals can restore the normal proposal before the shared incident clears. Analyze command-to-speed settling separately before claiming a physical 0.5 m/s ceiling. GNSS speed during a degraded position solution is not independent trusted speed evidence.','',
        'The longest uninterrupted both-assisted positive-AUTO source block was approximately **12:34:22.412–12:34:25.166**, route CTE maximum **0.104 m**. Several episodes switch assistance source within one shared incident; see the complete table below.','',
        'Recovery position/heading steps in analysis.json compare consecutive producer statements across recovery. They include real motion and timestamp differences and must not be labelled pure estimation error. During a GNSS outage there is no simultaneous independent Fixed position reference.','',
        '## 2. Stops from persistent or recurring degradation','',
        'All seven pose stops were allowance expiry, not identified encoder dropout or IMU reader failure. “Persistent” here includes recurring losses without the required five continuous healthy seconds. A short recovery does not reset the shared incident clock. Thus a stop can occur 6–8 s after the original incident began, immediately on a new brief degradation after a healthy interval; this does not mean continuous assistance was allowed for 6–8 s.','',
        '| AUTO stopped | Shared incident began | Source failing at stop | Recorded gate detail | Both confirmed again | Actual AUTO resumed |',
        '|---|---|---|---|---|---|']
    for s in stop_rows:
        if s['category']!='POSE_SUPPORT':continue
        g=s['raw_quality']
        gate=('Position '+str(g['fix_quality']) if s['source']=='POSITION_ASSISTED' else
              'Heading carrier '+str(g['carrier']) if g['carrier']!='fixed' else f"Heading accuracy {g['relpos_heading_accuracy_deg']:.3f} deg > 1 deg")
        report.append(f"| {clock(s['time'])} | {clock(s['incident_start'])} | {s['source']} | {gate} | {clock(s['first_confirmed_recovery'])} | {clock(s['next_auto_time'])} |")
    report+=['',
        'In particular, Fixed carrier and headValid=true were insufficient at **12:27:07**, **12:31:45** and **13:02:04**: heading accuracy estimates exceeded the configured 1 degree criterion (1.096, 1.289 and 1.349 degrees respectively). Those stops should not be described simply as carrier Float.','',
        'The stop at **13:01:44.396** says “Pose unavailable: supported”. The bridge independently rejected the elapsed allowance while the previously read producer statement still said supported; the following producer state says assistance_expired. This is a reason-string timing inconsistency, not a distinct sensor fault or evidence that the bridge allowed continued motion. The generic live messages need refinement; no change is made here.','',
        '**Separate phone interruption:** at **12:28:11.289**, the bridge recorded “communications degraded was not pre-authorized” and phone_link_fresh=false. Navigation was supported, GNSS confirmed, route CTE approximately 0.106 m. AUTO resumed at **12:28:42.200**. This was not an RTK/heading or corridor stop. The radio/network/browser cause of the freshness lapse is not isolated by that reason alone.','',
        '## 3. Corridor and route-recovery events','',
        '| AUTO stopped | Progress | Route CTE at join | Legacy lookahead lateral error | GNSS | Outcome |',
        '|---|---:|---:|---:|---|---|']
    for s in stop_rows:
        if s['category']!='CORRIDOR':continue
        outcome='Resumed '+clock(s['next_auto_time'])+' after Manual repositioning' if s['next_auto_time'] else 'No subsequent actual AUTO'
        report.append(f"| {clock(s['time'])} | {s['progress_m']:.3f} m | {s['route_cte_m']:.3f} m | {s['lookahead_error_m']:.3f} m | Fixed position and heading | {outcome} |")
    report+=['',
        'The first stop is in **backyard_boundary_exit_arc**. The second is in **overroad_to_front**. Both occurred while turning; lookahead error can grow from heading/target geometry even when distance to the route is much smaller. This supports reviewing whether the legacy abs(yt) field is appropriate for the corridor policy; it does not authorize deleting the check or raising its limit. The recorded configured limit is 2 m on abs(yt), not 2 m route-distance CTE.','',
        'At the first stop route CTE subsequently grew to roughly 1.525 m while output was Pause. Do not attribute the later stationary/repositioning value to continued commanded AUTO tracking. Controller state RUNNING and driving=True can persist while the bridge holds Pause or accepts Manual.','',
        'After the final corridor stop, further AUTO requests did not produce AUTO output. Later Manual movement advanced controller progress to 662.586 m. Sensor expiry then interrupted controller recovery too. At **13:07:26.985**, **13:08:35.988** and **13:10:51.989**, confirmed-source stability was followed by reacquisition BLOCKED: no eligible same-phase forward path within 2 m distance / 60 degree heading and the next 2 m of progress. Repeated PAUSE/AUTO cannot resolve that geometry.','',
        'The earlier live reacquire_detail “acquired segment 785…” was retained from a prior successful acquisition while state remained TRACKING. It was historical context, not a newly calculated nearby resume point. Actual phase/progress and current geometry must be used; the live Manual guidance was recalculated from the posted coordinates, not that stale detail.','',
        '## Interpretation limits and next decisions','',
        '- The central test objective was exercised: real AUTO output continued with encoder/IMU assistance, including both degraded together.',
        '- Shared five-second incidents and operator latches operated, but short healthy returns and reason-string timing make explanations confusing. Consider explicitly reporting incident age, current source failure and recovery-stability progress.',
        '- Review legacy lookahead-error corridor ownership/metric before the next field run. Route CTE and allowed obstacle clearance are different concepts; choose a reviewed policy rather than a convenient larger threshold.',
        '- Measure actual speed settling and steering response around source changes. The commanded cap is not a demonstrated physical speed ceiling.',
        '- Full boundary completion and repeatability are not established. No production changes, new limits or field approvals are inferred by this report.','',
        '## Evidence and replay','',
        'Archive **175,555,118 bytes**, SHA256 **0c52bf752ce05150ac8854bdcf56d23631fb712516a3d2d36d5d74dcea9142cc** matches sidecar and Pi. All **107 daily file hashes**, **seven segment manifests** and both phone-log families (**8 files**) verified. Native consumed channel counts match closed metadata. Runtime collection identifies clean Pi commit **d02af34**; later pull to **825b2bf** was documentation only.',
        '','Replay covers approximately **12:24:56–13:11:35 Eastern**, including AUTO, lengthy Pause, Manual repositioning and return. It retains full-rate IMU analysis/envelopes with 200 ms playback bins and additional health transitions. Raw GNSS trail is colored; orange overlay is recorded encoder-assisted navigation. A Float GNSS versus estimate separation is not position error. Complete data tables: analysis.json, stop_details.json and EVENTS.md.',
        '','Recorder metadata commits describe recorder startup and can precede later pulls; the replay labels that explicitly. Do not infer the producer/controller version solely from the first recorder segment metadata.',
        '',
        'The final KeyboardInterrupt is the operator Ctrl+C closing the dashboard/controller after the run. It is not the initiating cause of earlier stops. Raw evidence remains outside Git and unchanged.','']
    (out/'REPORT.md').write_text('\n'.join(report),encoding='utf-8',newline='\n')
    table=['# December 2 assistance episodes and accepted mode changes','',
        'All times Eastern. Episodes are contiguous degradation, not fresh five-second budgets. Only supported positive actual AUTO samples contribute CTE.','',
        '| Episode | Loss start | Recovery | Wall duration | Source types in episode | AUTO sample exposure | Median CTE | Maximum CTE |',
        '|---:|---|---|---:|---|---:|---:|---:|']
    for e in active:
        c=e['actual_supported_auto_cte'];table.append(f"| {e['id']} | {clock(e['start'])} | {clock(e['end'])} | {e['duration_s']:.2f} s | {', '.join(e['types'])} | {c['n']/20:.2f} s | {c['median']:.3f} m | {c['maximum']:.3f} m |")
    table+=['','## Accepted phone mode changes','', '| Time | From | To | Reason |','|---|---|---|---|']
    table += [f"| {clock(m['time'])} | {m['from_mode']} | {m['to_mode']} | {m['reason']} |" for m in d['phone_modes']]
    table+=['','Server acceptance is not actual actuator output. See analysis.json actual_output_changes for the joined decision.']
    (out/'EVENTS.md').write_text('\n'.join(table)+'\n',encoding='utf-8',newline='\n')
    (out/'README.md').write_text('# December 2 boundary AUTO replay\n\nOpen replay_20261202_assisted_boundary_auto.html in a browser; everything is embedded.\nGrey dashed = mission; colored = raw GNSS; orange = encoder-assisted navigation.\nUse event search AUTO STOP, Degradation or BLOCKED. All times Eastern.\nRead REPORT.md for findings and limitations, EVENTS.md for episode/mode tables.\nNo production changes were made.\n',encoding='utf-8',newline='\n')
    (out/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(out.iterdir()) if p.is_file() and p.name!='SHA256SUMS'),encoding='utf-8',newline='\n')

if __name__=='__main__':main()
