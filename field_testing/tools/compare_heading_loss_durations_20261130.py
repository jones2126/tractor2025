"""2026-11-30: event-duration comparison, explicitly excluding censored events."""
from pathlib import Path
import datetime as dt
import hashlib
import json
import math
import statistics

BASE=Path('field_testing/sites/62_Collins_multi_boundary_20260915')
OUT=BASE/'analysis/20261130_heading_readiness/duration_comparison'
WINDOWS=[('2026-11-28','13:29:21','13:37:42'),('2026-11-30','14:27:40','14:39:44')]

def main():
    results=[]
    for day,start,end in WINDOWS:
        a=dt.datetime.fromisoformat(f'{day}T{start}-05:00').timestamp()
        b=dt.datetime.fromisoformat(f'{day}T{end}-05:00').timestamp()
        rows=[]
        for path in sorted((BASE/f'runs/{day.replace("-", "")}_manual/{day}').glob('telemetry_*/pose.jsonl')):
            for line in path.open():
                r=json.loads(line);p=r['payload'];utc=p.get('utc',r['utc']);t=dt.datetime.fromisoformat(utc).timestamp()
                if a-2<=t<=b+2:rows.append((t,p['monotonic_s'],p['pose']['quality'],utc))
        rows.sort(key=lambda r:r[1]);incidents=[];i=0
        while i<len(rows):
            if rows[i][2]['heading_healthy']:i+=1;continue
            j=i+1
            while j<len(rows) and not rows[j][2]['heading_healthy']:j+=1
            loss=rows[i];recovery=rows[j] if j<len(rows) else None
            if loss[0]<=b and (not recovery or recovery[0]>a):
                complete=i>0 and loss[0]>=a and recovery is not None and recovery[0]<=b
                incidents.append(dict(loss_eastern=dt.datetime.fromisoformat(loss[3]).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds'),
                    recovery_eastern=dt.datetime.fromisoformat(recovery[3]).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds') if recovery else None,
                    complete_in_window=complete,duration_s=recovery[1]-loss[1] if complete else None,
                    observed_in_window_s=min(b,recovery[0] if recovery else b)-max(a,loss[0]),
                    position_healthy_throughout=all(r[2]['position_healthy'] for r in rows[i:j])))
            i=j
        durations=sorted(r['duration_s'] for r in incidents if r['complete_in_window'])
        results.append(dict(date=day,window_eastern=[start,end],complete_events=len(durations),
            median_s=statistics.median(durations) if durations else None,
            p95_s=durations[math.ceil(.95*len(durations))-1] if durations else None,
            maximum_s=max(durations) if durations else None,
            incomplete_events=sum(not r['complete_in_window'] for r in incidents),events=incidents))
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'comparison.json').write_text(json.dumps(results,indent=2)+'\n')
    report=['# Heading degradation duration comparison — November 30, 2026','',
        'Previous driving test was November 28, not November 29. Selected windows '
        'include intervening stops but exclude startup/settling and the later '
        'parked software mask on November 28.','',
        '| Test date | Eastern window | Completed events | Median s | P95 s | Maximum s | Incomplete events |',
        '|---|---|---:|---:|---:|---:|---:|']
    for r in results:
        report.append(f"| {r['date']} | {'–'.join(r['window_eastern'])} | {r['complete_events']} | {r['median_s']:.2f} | {r['p95_s']:.2f} | {r['maximum_s']:.2f} | {r['incomplete_events']} |")
    report+=['','An event is consecutive recorded pose snapshots with '
        '`pose.quality.heading_healthy == false`; recovery is the first healthy '
        'snapshot. Duration uses source monotonic time. RTK position loss alone '
        'does not count as heading degradation. These checks include heading '
        'freshness, carrier/validity flags, accuracy and baseline, not just '
        'carrier status. Sampling resolution is approximately 50 ms. No debounce '
        'or merging across brief recoveries. Each completed event has equal '
        'weight; P95 uses nearest rank. With these small counts P95 is near '
        'the observed maximum (equal to it for November 30), not a confident '
        'upper bound on future outages.','',
        'Incomplete events are excluded from median/P95 rather than assigned '
        'their partial duration. November 30 has a heading loss beginning '
        '14:38:06.333 which remains unhealthy at 14:39:44: at least 97.67 seconds '
        'within this window. It also involves unhealthy RTK position and must '
        'not be hidden by the short completed-event statistics. See comparison.json '
        'for all event boundaries and RTK health.','']
    (OUT/'REPORT.md').write_text('\n'.join(report),encoding='utf-8')
    (OUT/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n' for p in sorted(OUT.iterdir()) if p.name!='SHA256SUMS'))
    print(json.dumps(results,indent=2))

if __name__=='__main__':main()
