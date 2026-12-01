"""2026-12-01: verified offline Auto stops, phone mode cycles and recovery geometry."""
from pathlib import Path
import bisect,csv,datetime as dt,hashlib,json,math,statistics,sys,importlib.util
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tractor_rpi.tools.export_telemetry_run import verify

BASE=Path('field_testing/sites/62_Collins_multi_boundary_20260915')
ROOT=BASE/'runs/20261201_imu_boundary_auto/2026-12-01'
OUT=BASE/'analysis/20261201_imu_boundary_auto'
def epoch(u):return dt.datetime.fromisoformat(u).timestamp()
def local(t):return dt.datetime.fromtimestamp(t,dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
def index(rows):
    times=[r[0] for r in rows]
    def at(t,age=.3):
        i=bisect.bisect_right(times,t)-1
        return rows[i][1] if i>=0 and 0<=t-times[i]<=age else {}
    return at
def summary(values):
    a=sorted(values)
    return dict(n=len(a),median=statistics.median(a),p95=a[math.ceil(.95*len(a))-1],maximum=max(a)) if a else dict(n=0)

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    verified={p.name:verify(p) for p in sorted(ROOT.glob('telemetry_*'))}
    daily=next(ROOT.glob('shutdown_evidence_*/DAILY_SHA256SUMS'))
    for line in daily.read_text().splitlines():
        h,n=line.split('  ',1);p=ROOT/n
        with p.open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==h,n
    pursuit=[]
    for x in csv.DictReader(next(ROOT.glob('phase1_pursuit_*.csv')).open()):
        try:t=float(x['timestamp'])
        except ValueError:continue # descriptive second header row
        pursuit.append((t,x))
    a=epoch('2026-12-01T14:30:00-05:00');b=epoch('2026-12-01T14:48:00-05:00')
    channels={c:[] for c in ('status','pose','gnss')}
    for channel in channels:
        for p in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
            for line in p.open():
                r=json.loads(line);x=r['payload'];t=epoch(x.get('utc',r['utc']))
                if not a<=t<=b:continue
                if channel=='status':
                    st,tr=x.get('steering',{}),x.get('transmission',{})
                    x=dict(arb=x.get('rpi_arbitrator',{}),steering=st,transmission=tr)
                channels[channel].append((t,x))
        channels[channel].sort(key=lambda r:r[0])
    status,pose,gps,pp=map(index,(channels['status'],channels['pose'],channels['gnss'],pursuit))
    phone=[]
    for p in ROOT.rglob('wifi_primary_control_*.jsonl'):
        for line in p.open():
            x=json.loads(line)
            if x.get('event')=='mode_transition' and a<=epoch(x['time'])<=b:
                phone.append(dict(time=local(epoch(x['time'])),epoch=epoch(x['time']),from_mode=x['from_mode'],to_mode=x['to_mode'],reason=x.get('reason')))
    phone.sort(key=lambda r:r['epoch'])
    # Output transitions are authoritative; pursuit "driving" means proposals,
    # not actual motion. Join diagnostics without treating repeats as incidents.
    changes=[];last=None
    for t,x in channels['status']:
        arb=x['arb'];key=(arb.get('actual_serial_output'),arb.get('requested_mode'),arb.get('exact_reason'))
        if key!=last:
            p=pose(t);q=p.get('pose',{}).get('quality',{});nav=p.get('navigation',{});c=pp(t)
            changes.append(dict(time=local(t),epoch=t,actual=key[0],requested=key[1],reason=key[2],
                decision=arb.get('joined_decision'),drive=arb.get('joined_drive'),phone_fresh=arb.get('phone_link_fresh'),
                failed_health=[k for k,v in arb.get('health',{}).items() if v is False],
                position_healthy=q.get('position_healthy'),heading_healthy=q.get('heading_healthy'),
                heading_assisted=nav.get('heading_assisted'),assistance_elapsed_s=nav.get('assisted_elapsed_s'),
                pose_supported=nav.get('supported'),fix=gps(t).get('fix_quality'),carrier=gps(t).get('carrier'),
                progress=c.get('path_progress_m'),controller_reason=c.get('wait_reason'),reacquire=c.get('reacquire_detail')))
            last=key
    stops=[];last_actual=None
    for c in changes:
        if last_actual=='AUTO_MPS' and c['actual']!='AUTO_MPS':stops.append(c)
        last_actual=c['actual']
    ppchanges=[];last=None
    for t,x in pursuit:
        reason=x['wait_reason'];reason='settling' if reason.startswith('GPS/heading stable') else reason.split(';')[0]
        key=(x['driving'],x['reacquire_state'],reason)
        if key!=last:
            ppchanges.append(dict(time=local(t),epoch=t,driving=x['driving'],state=x['reacquire_state'],reason=reason,
                detail=x['reacquire_detail'],progress=x['path_progress_m'],fix=x['fix_quality'],source=x['heading_source']))
            last=key
    # Actual motion/CTE comparison: require bridge AUTO, positive selected speed,
    # a supported pose and fresh Fixed position. No Manual return contamination.
    cte={};assisted=[]
    for t,x in pursuit:
        arb=status(t).get('arb',{});nav=pose(t).get('navigation',{})
        if arb.get('actual_serial_output')!='AUTO_MPS' or not (arb.get('joined_drive',0)>0) or not nav.get('supported'):continue
        try:v=float(x['route_cross_track_err_m'])
        except ValueError:continue
        source=x['heading_source'];cte.setdefault(source,[]).append(v)
        if source=='IMU_ASSISTED':assisted.append(dict(time=local(t),cte=v,drive=arb.get('joined_drive'),elapsed=nav.get('assisted_elapsed_s')))
    results=dict(verified_segments=verified,phone_mode_changes=phone,actual_output_changes=changes,actual_auto_interruptions=stops,
        controller_changes=ppchanges,cte_by_heading_source={k:summary(v) for k,v in cte.items()},assisted_actual_samples=assisted,
        pursuit_start=local(pursuit[0][0]),pursuit_end=local(pursuit[-1][0]))
    # Re-run the actual read-only projection/reacquisition geometry, holding the
    # logged progress fixed. Wider bounds are counterfactual, never live advice.
    spec=importlib.util.spec_from_file_location('boundary_geometry',Path('tractor_rpi/pure-pursuit/pure_pursuit_controller_20261022.py'))
    controller=importlib.util.module_from_spec(spec);spec.loader.exec_module(controller)
    source=next(ROOT.glob('shutdown_evidence_*/mission/mission.txt'))
    route=[list(map(float,line.split())) for line in source.read_text().splitlines()]
    lat0,lon0=route[0][:2];scale=111320*math.cos(math.radians(lat0))
    c=controller.PurePursuit.__new__(controller.PurePursuit)
    c.path=[((r[1]-lon0)*scale,(r[0]-lat0)*110540,*r[2:]) for r in route]
    c._build_arc_lengths()
    audit=next(ROOT.glob('shutdown_evidence_*/mission/*_audit.csv'))
    c.path_phases=[r['phase'] for r in csv.DictReader(audit.open(encoding='utf-8-sig'))]
    geometry=[]
    for clock in ('14:39:09.8','14:39:12','14:39:53.5','14:40:15','14:41:01','14:41:47.2','14:42:40.95','14:42:46.85','14:44:48.6'):
        t=epoch('2026-12-01T'+clock+'-05:00');row=pp(t)
        if not row or not row.get('lat'):continue
        x,y=(float(row['lon'])-lon0)*scale,(float(row['lat'])-lat0)*110540
        heading=math.radians(90-float(row['heading_compass_deg']))
        c.progress_s=float(row['path_progress_m']);c.idx=max(0,bisect.bisect_right(c.cumulative_s,c.progress_s)-1)
        phase=c.path_phases[c.idx]
        item=dict(time=local(t),x=x,y=y,heading_deg=row['heading_compass_deg'],progress=c.progress_s,
                  fix=row['fix_quality'],source=row['heading_source'])
        for width in (2,5,30):
            candidates=c._projection_candidates(x,y,heading,end_s=min(c.cumulative_s[-1],c.progress_s+width))
            candidates=[p for p in candidates if c._segment_phase(p['segment'])==phase]
            nearest=min(candidates,key=lambda p:p['distance']) if candidates else None
            valid=[p for p in candidates if p['distance']<=2 and p['heading_error']<=math.pi/3]
            item[str(width)]=dict(nearest=nearest,valid_candidates=len(valid))
        geometry.append(item)
    results['recovery_geometry']=geometry
    assists=[]
    for r in assisted:
        t=epoch(r['time'])
        if not assists or t-assists[-1]['last_epoch']>.15:
            assists.append(dict(start=r['time'],last=r['time'],last_epoch=t,rows=1,max_selected_mps=r['drive']))
        else:
            assists[-1].update(last=r['time'],last_epoch=t,rows=assists[-1]['rows']+1,max_selected_mps=max(assists[-1]['max_selected_mps'],r['drive']))
    for r in assists:r['sample_span_s']=r['last_epoch']-epoch(r['start'])
    results['actual_assisted_intervals']=assists
    hchanges=[];last=None
    for t,p in channels['pose']:
        nav=p.get('navigation',{});q=p.get('pose',{}).get('quality',{})
        key=(q.get('position_healthy'),q.get('heading_healthy'),nav.get('supported'))
        if key!=last and epoch('2026-12-01T14:39:00-05:00')<=t<=epoch('2026-12-01T14:43:00-05:00'):
            hchanges.append(dict(time=local(t),position=key[0],heading=key[1],supported=key[2],elapsed=nav.get('assisted_elapsed_s')))
        last=key
    results['final_recovery_quality_changes']=hchanges
    manual=[]
    for i,event in enumerate(phone):
        if event['to_mode']!='manual':continue
        end=phone[i+1]['epoch'] if i+1<len(phone) else b
        rows=[p for t,p in channels['status'] if event['epoch']<=t<=end and p['arb'].get('actual_serial_output')=='MANUAL_PERCENT']
        speeds=[p.get('speed_mps') for t,p in channels['gnss'] if event['epoch']<=t<=end and isinstance(p.get('speed_mps'),(int,float))]
        manual.append(dict(start=event['time'],end=local(end),maximum_selected_drive_percent=max((p['arb'].get('joined_drive',0) for p in rows),default=None),
                           reported_speed_mps=summary(speeds)))
    results['manual_intervals']=manual
    (OUT/'analysis.json').write_text(json.dumps(results,indent=2)+'\n')
    print('MANIFESTS',len(verified),'DAILY HASHES VERIFIED')
    print('AUTO INTERRUPTIONS',json.dumps(stops,indent=2))
    print('CTE',json.dumps(results['cte_by_heading_source'],indent=2))

if __name__=='__main__':main()
