"""2026-12-02: verified recorded assistance and actual bridge stop analysis.

Read-only offline analysis. No production imports with hardware side effects.
"""
from pathlib import Path
import bisect,csv,datetime as dt,hashlib,json,math,statistics,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tractor_rpi.tools.export_telemetry_run import verify

BASE=Path('field_testing/sites/62_Collins_multi_boundary_20260915')
ROOT=BASE/'runs/20261202_assisted_boundary_auto/2026-12-02'
OUT=BASE/'analysis/20261202_assisted_boundary_auto'
def epoch(s):return dt.datetime.fromisoformat(s).timestamp()
def local(t):return dt.datetime.fromtimestamp(t,dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
def number(v):
    try:return float(v)
    except (ValueError,TypeError):return None
def stats(values):
    a=sorted(v for v in values if v is not None and math.isfinite(v))
    return dict(n=len(a),median=statistics.median(a),p95=a[math.ceil(.95*len(a))-1],maximum=max(a),minimum=min(a)) if a else dict(n=0)
def index(rows):
    ts=[x[0] for x in rows]
    def at(t,age=.3):
        i=bisect.bisect_right(ts,t)-1
        return rows[i][1] if i>=0 and 0<=t-ts[i]<=age else {}
    return at
def source(nav):
    return 'BOTH_ASSISTED' if nav.get('position_assisted') and nav.get('heading_assisted') else 'POSITION_ASSISTED' if nav.get('position_assisted') else 'HEADING_ASSISTED' if nav.get('heading_assisted') else 'GNSS'
def distance(a,b):
    return math.hypot((a['lat']-b['lat'])*110540,(a['lon']-b['lon'])*111320*math.cos(math.radians(b['lat'])))

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    verified={p.name:verify(p) for p in sorted(ROOT.glob('telemetry_*'))}
    receipt=next(ROOT.glob('shutdown_evidence_*/DAILY_SHA256SUMS'))
    checked=0
    for line in receipt.read_text(encoding='utf-8').splitlines():
        digest,name=line.split('  ',1)
        with (ROOT/name).open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==digest,name
        checked+=1
    pp=[]
    for row in csv.DictReader(next(ROOT.glob('phase1_pursuit_*.csv')).open(encoding='utf-8')):
        t=number(row['timestamp'])
        if t is not None:pp.append((t,row))
    begin,end=pp[0][0]-30,pp[-1][0]+30
    channels={c:[] for c in ('status','pose','gnss','encoders')}
    for ch in channels:
        for p in sorted(ROOT.glob('telemetry_*/'+ch+'.jsonl')):
            for line in p.open(encoding='utf-8'):
                r=json.loads(line);x=r['payload'];t=epoch(x.get('utc',r['utc']))
                if not begin<=t<=end:continue
                if ch=='status':x={k:x.get(k,{}) for k in ('rpi_arbitrator','steering','transmission','rpi_command_lease')}
                elif ch=='pose':x=dict(navigation=x.get('navigation',{}),quality=x.get('pose',{}).get('quality',{}),monotonic_s=x['monotonic_s'])
                channels[ch].append((t,x))
        channels[ch].sort(key=lambda x:x[0])
    status,pose,gps,pursuit=map(index,(channels['status'],channels['pose'],channels['gnss'],pp))
    wheel_rates={};scales=dict(L=11324.463159335863,R=11303.42226070444)
    for side in 'LR':
        rates=[];last=None
        for t,p in channels['encoders']:
            if p['side']!=side:continue
            interval=None if last is None else ((p['device_ms']-last)&0xffffffff)/1000
            rates.append((t,dict(speed=p['delta_ticks']/scales[side]/interval if interval and 0<interval<=.5 and p.get('contiguous') else None)))
            last=p['device_ms']
        wheel_rates[side]=index(rates)
    def describe(t):
        st=status(t);arb=st.get('rpi_arbitrator',{});p=pose(t);nav=p.get('navigation',{});g=gps(t);c=pursuit(t)
        return dict(time=local(t),epoch=t,actual=arb.get('actual_serial_output'),requested=arb.get('requested_mode'),
            drive=arb.get('joined_drive'),reason=arb.get('exact_reason'),guidance=arb.get('operator_guidance'),
            phone_fresh=arb.get('phone_link_fresh'),failed_health=[k for k,v in arb.get('health',{}).items() if v is False],
            supported=nav.get('supported'),pose_reason=nav.get('reason'),source=source(nav),elapsed_s=nav.get('assisted_elapsed_s'),
            position_confirmed=nav.get('position_confirmed'),heading_confirmed=nav.get('heading_confirmed'),
            fix=g.get('fix_quality'),carrier=g.get('carrier'),diff_age=g.get('diff_age'),
            progress_m=number(c.get('path_progress_m')),route_cte_m=number(c.get('route_cross_track_err_m')),
            lookahead_error_m=number(c.get('cross_track_err_m')),heading_deg=number(c.get('heading_compass_deg')),
            waypoint=c.get('waypoint_idx'),target_lat=c.get('target_lat'),target_lon=c.get('target_lon'),
            controller_reason=c.get('wait_reason'),reacquire=c.get('reacquire_state'),detail=c.get('reacquire_detail'))
    changes=[];old=None;stops=[];last_actual=None
    for t,x in channels['status']:
        arb=x['rpi_arbitrator'];key=(arb.get('actual_serial_output'),arb.get('requested_mode'),arb.get('exact_reason'))
        if key!=old:
            row=describe(t);changes.append(row)
            if last_actual=='AUTO_MPS' and key[0]!='AUTO_MPS':
                reason=row['reason'] or ''
                row['category']='CORRIDOR' if 'inside_route_corridor' in reason else 'POSE_SUPPORT' if 'Pose unavailable' in reason else 'OPERATOR' if 'operator requested' in reason else 'PHONE_LINK' if 'communications degraded' in reason else 'OTHER'
                stops.append(row.copy())
            last_actual=key[0];old=key
    modes=[]
    for p in ROOT.rglob('wifi_primary_control_*.jsonl'):
        for line in p.open(encoding='utf-8'):
            r=json.loads(line);t=epoch(r['time'])
            if r.get('event')=='mode_transition' and begin<=t<=end:
                modes.append(dict(time=local(t),epoch=t,from_mode=r['from_mode'],to_mode=r['to_mode'],reason=r.get('reason')))
    modes.sort(key=lambda x:x['epoch'])
    # Native producer episodes retain one shared incident across brief recovery.
    episodes=[];active=None;previous=None
    for t,p in channels['pose']:
        nav=p['navigation'];assisted=source(nav)!='GNSS'
        if assisted and active is None:
            active=dict(start=local(t),start_epoch=t,types=set(),unsupported=set(),supported_samples=0,
                actual_auto_samples=0,positive_auto_samples=0,max_elapsed_s=0.,recovery=None)
        if active and assisted:
            active['types'].add(source(nav));active['supported_samples']+=int(nav.get('supported') is True)
            if nav.get('supported') is not True:active['unsupported'].add(nav.get('reason'))
            active['max_elapsed_s']=max(active['max_elapsed_s'],nav.get('assisted_elapsed_s') or 0.)
            arb=status(t).get('rpi_arbitrator',{})
            if arb.get('actual_serial_output')=='AUTO_MPS':
                active['actual_auto_samples']+=1
                active['positive_auto_samples']+=int(arb.get('joined_drive',0)>0)
            active['last_epoch']=t
        if active and not assisted:
            active.update(end=local(t),duration_s=t-active['start_epoch'],recovered=True)
            if previous:
                a=previous[1]['navigation']
                if a.get('position_assisted') and all(number(n.get(k)) is not None for n in (a,nav) for k in ('lat','lon')):
                    active['recovery_position_step_m']=distance(a,nav)
                    active['recovery_gap_s']=t-previous[0]
                if a.get('heading_assisted') and number(a.get('heading_deg')) is not None:
                    active['recovery_heading_step_deg']=(nav['heading_deg']-a['heading_deg']+180)%360-180
            active['recovery']=describe(t);episodes.append(active);active=None
        previous=(t,p)
    if active:
        active.update(end=local(channels['pose'][-1][0]),duration_s=channels['pose'][-1][0]-active['start_epoch'],recovered=False)
        episodes.append(active)
    for i,e in enumerate(episodes,1):e.update(id=i,types=sorted(e['types']),unsupported=sorted(v for v in e['unsupported'] if v))
    metrics={};assist_runs=[];last_t=None
    episode_starts=[e['start_epoch'] for e in episodes]
    for e in episodes:e['auto_cte_values']=[]
    for t,c in pp:
        arb=status(t).get('rpi_arbitrator',{});nav=pose(t).get('navigation',{})
        actual=arb.get('actual_serial_output')=='AUTO_MPS' and arb.get('joined_drive',0)>0 and nav.get('supported') is True
        if not actual:continue
        kind=source(nav);bucket=metrics.setdefault(kind,dict(cte=[],lookahead=[],gps_speed=[],wheel_speed=[],selected_speed=[],steering_error=[],times=[]))
        ei=bisect.bisect_right(episode_starts,t)-1
        if kind!='GNSS' and ei>=0 and t<=episodes[ei].get('last_epoch',t)+.05:
            episodes[ei]['auto_cte_values'].append(number(c.get('route_cross_track_err_m')))
        bucket['times'].append(t)
        for key,column in (('cte','route_cross_track_err_m'),('lookahead','cross_track_err_m'),('gps_speed','actual_speed_mps')):bucket[key].append(number(c.get(column)))
        bucket['selected_speed'].append(arb['joined_drive'])
        speeds=[wheel_rates[s](t).get('speed') for s in 'LR']
        if all(v is not None for v in speeds):bucket['wheel_speed'].append(sum(speeds)/2)
        st=status(t).get('steering',{});bucket['steering_error'].append(abs(st.get('error',0)))
        if kind!='GNSS':
            if not assist_runs or last_t is None or t-last_t>.15 or assist_runs[-1]['source']!=kind:
                assist_runs.append(dict(start=local(t),start_epoch=t,last_epoch=t,source=kind,rows=0,ctes=[],speeds=[],elapsed=[]))
            run=assist_runs[-1];run['last_epoch']=t;run['rows']+=1
            run['ctes'].append(number(c.get('route_cross_track_err_m')));run['speeds'].append(arb['joined_drive']);run['elapsed'].append(nav.get('assisted_elapsed_s'))
            last_t=t
        else:last_t=None
    for run in assist_runs:
        run.update(end=local(run['last_epoch']),span_s=run['last_epoch']-run['start_epoch'],cte=stats(run.pop('ctes')),
            selected_speed=stats(run.pop('speeds')),elapsed=stats(run.pop('elapsed')))
    for kind,v in metrics.items():
        ts=v.pop('times');v.update(rows=len(ts),sample_exposure_s=len(ts)/20,first=local(ts[0]),last=local(ts[-1]))
        for k in ('cte','lookahead','gps_speed','wheel_speed','selected_speed','steering_error'):v[k]=stats(v[k])
    for e in episodes:
        e['actual_supported_auto_cte']=stats(e.pop('auto_cte_values'))
    controllers=[];old=None
    for t,c in pp:
        reason=c.get('wait_reason','');reason='settling' if reason.startswith('GPS/heading stable') else reason
        key=(c.get('reacquire_state'),reason,c.get('software_paused'))
        if key!=old:
            controllers.append(dict(time=local(t),epoch=t,state=key[0],reason=key[1],software_paused=key[2],detail=c.get('reacquire_detail'),progress_m=number(c.get('path_progress_m'))))
            old=key
    # Join each stop to the last actual Auto samples, recovery and operator attempt.
    for stop in stops:
        t=stop['epoch'];near=[e['id'] for e in episodes if e['start_epoch']-.2<=t<=e.get('last_epoch',t)+.2]
        stop['sensor_episodes']=near
        stop['previous']=describe(t-.1)
        stop['subsequent_phone_selections']=[m for m in modes if t<=m['epoch']<=t+120]
        resume=next((r for r in changes if r['epoch']>t and r['actual']=='AUTO_MPS'),None)
        stop['next_auto_time']=resume['time'] if resume else None
    # Each contiguous position/heading loss is a sub-episode; the producer's
    # shared assisted_since joins losses separated by less than 5 s healthy.
    incidents={}
    for t,p in channels['pose']:
        nav=p['navigation'];since=nav.get('assisted_since')
        if since is None:continue
        key=round(since,3)
        inc=incidents.setdefault(key,dict(start=local(t-(nav['monotonic_s']-since)),start_epoch=t-(nav['monotonic_s']-since),last=local(t),types=set(),
            first_unsupported=None,first_unsupported_epoch=None,max_elapsed_s=0.,reasons=set()))
        inc['last']=local(t);inc['max_elapsed_s']=max(inc['max_elapsed_s'],nav.get('assisted_elapsed_s') or 0.)
        if source(nav)!='GNSS':inc['types'].add(source(nav))
        if not nav.get('supported'):
            inc['reasons'].add(nav.get('reason'))
            if inc['first_unsupported'] is None:inc['first_unsupported']=local(t);inc['first_unsupported_epoch']=t
    incidents=list(incidents.values())
    for i,inc in enumerate(incidents,1):
        inc['id']=i;inc['types']=sorted(inc['types']);inc['reasons']=sorted(x for x in inc['reasons'] if x)
        inc['stop_times']=[s['time'] for s in stops if inc['start_epoch']<=s['epoch']<=epoch(inc['last'])+.1 and s['category']=='POSE_SUPPORT']
    cap_rows=[]
    for t,c in pp:
        nav=pose(t).get('navigation',{});arb=status(t).get('rpi_arbitrator',{})
        if source(nav)=='GNSS' or nav.get('supported') is not True or arb.get('actual_serial_output')!='AUTO_MPS':continue
        if arb.get('joined_drive',0)>.50001:
            ep=next((e for e in episodes if e['start_epoch']<=t<=e.get('last_epoch',t)+.05),None)
            cap_rows.append(dict(time=local(t),age_from_subepisode_start_s=t-ep['start_epoch'] if ep else None,selected=arb['joined_drive']))
    result=dict(date='2026-12-02',verified_manifests=verified,daily_files_verified=checked,
        start=local(begin),end=local(end),start_epoch=begin,end_epoch=end,pursuit_start=local(pp[0][0]),pursuit_end=local(pp[-1][0]),
        final_progress_m=number(pp[-1][1].get('path_progress_m')),maximum_progress_m=max(float(c['path_progress_m']) for t,c in pp),
        actual_auto_stops=stops,actual_output_changes=changes,phone_modes=modes,sensor_episodes=episodes,
        actual_auto_metrics=metrics,actual_assisted_intervals=assist_runs,controller_changes=controllers,
        shared_incidents=incidents,cap_transition_rows=cap_rows)
    (OUT/'analysis.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(dict(stops=stops,metrics=metrics,assisted_runs=assist_runs,episodes=[e for e in episodes if e['positive_auto_samples'] or e['unsupported']],progress=result['maximum_progress_m']),indent=2))

if __name__=='__main__':main()
