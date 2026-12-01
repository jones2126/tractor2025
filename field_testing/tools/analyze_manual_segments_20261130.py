"""2026-11-30: stop-marker candidates, maneuver intervals, and PAUSE evidence.

Offline analysis only. Raw captures are preserved. CSV matrices are authored
with the bundled spreadsheet tool; labels do not assert operator intent.
"""
from pathlib import Path
import bisect
import datetime as dt
import hashlib
import json
import math
import statistics

ROOT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261130_manual/2026-11-30')
OUT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261130_manual_sensor_replay')
WORK=Path('outputs/replay_20261130')


def epoch(text):return dt.datetime.fromisoformat(text).timestamp()
def local(value):return dt.datetime.fromtimestamp(value,dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
def utc(value):return dt.datetime.fromtimestamp(value,dt.timezone.utc).isoformat()


def load(channel):
    rows=[]
    for p in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
        for line in p.open():
            r=json.loads(line);t=epoch(r['utc'])
            if epoch('2026-11-30T19:26:00+00:00')<=t<=epoch('2026-11-30T19:41:00+00:00'):
                rows.append((t,r['payload']))
    return rows


def lookup(rows):
    times=[x[0] for x in rows]
    def at(t,max_age=.35):
        i=bisect.bisect_right(times,t)-1
        return rows[i][1] if i>=0 and 0<=t-times[i]<=max_age else None
    return at


def analyze():
    gps=load('gnss');enc=load('encoders');statuses=load('status');poses=load('pose')
    wheel_rows={s:[(t,p) for t,p in enc if p['side']==s] for s in 'LR'}
    wheel_times={s:[t for t,p in wheel_rows[s]] for s in 'LR'}
    gps_times=[t for t,p in gps]
    status=lookup(statuses);pose=lookup(poses)
    start=epoch('2026-11-30T19:27:40+00:00')
    end=epoch('2026-11-30T19:39:44+00:00')
    grid=[]
    for gi,(t,g) in enumerate(gps):
        if not start<=t<=end:continue
        wheel_quiet=True
        for side in 'LR':
            times=wheel_times[side];data=wheel_rows[side]
            recent=data[bisect.bisect_left(times,t-1):bisect.bisect_right(times,t)]
            if (len(recent)<5 or t-recent[-1][0]>.35
                    or any(not p.get('contiguous') for _,p in recent)
                    or statistics.median(abs(p['reported_speed_mps']) for _,p in recent)>.03):
                wheel_quiet=False
        speed=g.get('speed_mps')
        fresh_speed=(g.get('speed_timestamp') and 0<=t-epoch(g['speed_timestamp'])<=.5)
        recent_speeds=[p['speed_mps'] for _,p in gps[bisect.bisect_left(gps_times,t-1):gi+1]
                       if isinstance(p.get('speed_mps'),(int,float)) and math.isfinite(p['speed_mps'])]
        gps_quiet=not fresh_speed or (recent_speeds and statistics.median(recent_speeds)<=.05)
        grid.append(dict(t=t,quiet=bool(wheel_quiet and gps_quiet),gps=g,status=status(t),pose=pose(t)))
    # Merge brief disturbances only if their independent speed/tick evidence
    # remains compatible with a stationary marker; never join a real traverse.
    # are approximate stop candidates, never proof of intent or zero slip.
    runs=[];a=None
    for i,r in enumerate(grid):
        if r['quiet'] and a is None:a=i
        if not r['quiet'] and a is not None:runs.append([a,i]);a=None
    if a is not None:runs.append([a,len(grid)-1])
    merged=[]
    def stationary_gap(a,b):
        if b-a>2:return False
        values=[p['speed_mps'] for t,p in gps if a<=t<=b and isinstance(p.get('speed_mps'),(int,float))]
        if not values or statistics.median(values)>.05 or max(values)>.1:return False
        scales={'L':11324.463159335863,'R':11303.42226070444}
        for side in 'LR':
            values=[p for t,p in wheel_rows[side] if a<=t<=b]
            if not values or not all(p.get('contiguous') for p in values):return False
            if abs(sum(p['delta_ticks'] for p in values))/scales[side]>.03:return False
        return True
    for a,b in runs:
        if merged and (grid[a]['t']-grid[merged[-1][1]]['t']<=.50 or stationary_gap(grid[merged[-1][1]]['t'],grid[a]['t'])):
            merged[-1][1]=b
        else:merged.append([a,b])
    stops=[(grid[a]['t'],grid[b]['t']) for a,b in merged if grid[b]['t']-grid[a]['t']>=3]
    if stops and end-stops[-1][1]<=.1:
        stops[-1]=(stops[-1][0],end)
    controls=[];active=None
    for t,p in statuses:
        if not start<=t<=end:continue
        arb=p.get('rpi_arbitrator',{})
        paused=arb.get('actual_serial_output')=='PAUSE'
        if paused and active is None:active=(t,arb)
        elif not paused and active:
            controls.append((active[0],t,active[1]));active=None
    if active:controls.append((active[0],end,active[1]))
    intervals=[];cursor=start
    for a,b in stops:
        if a>cursor:intervals.append(('between_stops',cursor,a))
        intervals.append(('stationary',a,b));cursor=b
    if cursor<end:intervals.append(('between_stops',cursor,end))
    result=[];events=[]
    for index,(kind,a,b) in enumerate(intervals,1):
        selected=[r for r in grid if a<=r['t']<b];duration=b-a
        if not selected:continue
        arb=[r['status'].get('rpi_arbitrator',{}) for r in selected if r['status']]
        speeds=[r['gps']['speed_mps'] for r in selected if isinstance(r['gps'].get('speed_mps'),(int,float))]
        drives=[x['joined_drive'] for x in arb if isinstance(x.get('joined_drive'),(int,float))]
        anchors=[r['pose']['pose']['heading_anchor_age_s'] for r in selected if r['pose'] and r['pose'].get('pose',{}).get('heading_anchor_age_s') is not None]
        overlap=sum(max(0.,min(b,q)-max(a,p)) for p,q,_ in controls)
        marker=kind=='stationary' and 10<=duration<=15
        row=dict(segment_id=index,kind=kind,start_eastern=local(a),end_eastern=local(b),duration_s=round(duration,3),
                 marker_10_to_15_s=marker,near_marker_8_to_18_s=kind=='stationary' and 8<=duration<=18,
                 control_pause_overlap_s=round(overlap,3),
                 mean_gnss_speed_mps=statistics.mean(speeds) if speeds else None,
                 maximum_gnss_speed_mps=max(speeds) if speeds else None,
                 median_selected_drive_percent=statistics.median(drives) if drives else None,
                 rtk_fixed_percent=100*sum(r['gps']['fix_quality']=='RTK Fixed' for r in selected)/len(selected),
                 heading_carrier_fixed_percent=100*sum(r['gps']['carrier']=='fixed' for r in selected)/len(selected),
                 maximum_gnss_anchor_age_s=max(anchors) if anchors else None,
                 manual_output_percent=100*sum(x.get('actual_serial_output')=='MANUAL_PERCENT' for x in arb)/len(arb) if arb else None,
                 description=('10-15 s stop marker candidate' if marker else 'Recorded PAUSE overlaps this interval' if overlap else 'Inferred stop; purpose unconfirmed' if kind=='stationary' else 'Between detected stops; may include creep/noise/short pauses; route identity unassigned'))
        result.append(row)
        if kind=='stationary':
            events += [dict(utc=utc(a),category='stop',label=f"Stop {index} begins; {duration:.1f} s"),dict(utc=utc(b),category='stop',label=f'Stop {index} ends')]
    pause_rows=[]
    for a,b,arb in controls:
        context='already paused at window start' if a-start<.1 else 'final parking' if b==end else 'mid-run PAUSE'
        prior=[(t,p) for t,p in statuses if a-2<=t<=a]
        stale=[(t,p) for t,p in prior if p.get('rpi_arbitrator',{}).get('phone_link_fresh') is False]
        pause_rows.append(dict(context=context,start_eastern=local(a),end_eastern=local(b),duration_s=b-a,
                               requested_mode=arb.get('requested_mode'),reason=arb.get('exact_reason'),
                               rtk_fixed_at_pause=arb.get('health',{}).get('rtk_fixed'),
                               heading_fixed_at_pause=arb.get('health',{}).get('heading_valid_fixed'),
                               phone_fresh_at_pause=arb.get('phone_link_fresh'),
                               phone_stale_in_preceding_2s=bool(stale),
                               last_stale_time=local(stale[-1][0]) if stale else None,
                               supervisor_guard=arb.get('guard'),input_fault=arb.get('input_fault'),
                               scheduler_fault_latched=arb.get('scheduler_fault_latched'),
                               operator_confirmation='Al does not recall whether PAUSE was pressed' if context=='mid-run PAUSE' else 'Not queried'))
        events.append(dict(utc=utc(a),category='control',label=context+': '+str(arb.get('exact_reason'))))
    manual=[p['rpi_arbitrator'] for t,p in statuses if start<=t<=end and p.get('rpi_arbitrator',{}).get('actual_serial_output')=='MANUAL_PERCENT']
    evidence=dict(controls=pause_rows,manual_snapshots=len(manual),manual_snapshots_rtk_not_fixed=sum(x.get('health',{}).get('rtk_fixed') is False for x in manual),
                  finding='No RTK-triggered Manual safety stop recorded. Brief phone freshness loss precedes mid-run PAUSE intent; actual trigger unconfirmed without phone-server/flight-recorder log.',
                  limitations=['Bridge reason labels a received Pause intent, not proof of a human button press.',
                               'Snapshot count is not the number of independent GNSS measurements.',
                               'Phone logs were not included in the downloaded bundle; SSH read attempt timed out.',
                               'Status fields can reflect different subsystem update times.'])
    OUT.mkdir(parents=True,exist_ok=True);WORK.mkdir(parents=True,exist_ok=True)
    (OUT/'segments_20261130.json').write_text(json.dumps(result,indent=2)+'\n')
    (OUT/'pause_investigation_20261130.json').write_text(json.dumps(evidence,indent=2)+'\n')
    (OUT/'replay_extra_events_20261130.json').write_text(json.dumps(events,indent=2)+'\n')
    matrices={name:[list(rows[0])]+[[row[k] for k in rows[0]] for row in rows] for name,rows in [('segments',result),('pauses',pause_rows)]}
    (WORK/'csv_inputs.json').write_text(json.dumps(matrices,allow_nan=False))
    print(json.dumps(dict(segment_rows=len(result),stops=[{k:x[k] for k in ('segment_id','start_eastern','end_eastern','duration_s','marker_10_to_15_s')} for x in result if x['kind']=='stationary'],pause_evidence=evidence),indent=2))


if __name__=='__main__':analyze()
