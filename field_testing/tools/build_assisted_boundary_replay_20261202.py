"""2026-12-02: established offline sensor replay with actual assisted pose."""
from pathlib import Path
import csv,json,math
import build_tractor01_sensor_replay_20261128 as shared
import analyze_assisted_boundary_20261202 as analysis

def lean_load(root,channel,start,end):
    """Keep only fields consumed by the shared UI; count all native records."""
    rows=[];count=0
    for path in sorted(root.glob('telemetry_*/'+channel+'.jsonl')):
        for line in path.open(encoding='utf-8'):
            r=json.loads(line);count+=1;x=r['payload'];t=analysis.epoch(x.get('utc',r['utc']))
            if not start-1<=t<=end:continue
            if channel=='gnss':continue  # Count/provenance only; raw positions come from IMU snapshots.
            if channel=='status':
                x=dict(steering=dict(current=x.get('steering',{}).get('current')),
                    transmission=dict(vin_voltage_mV=x.get('transmission',{}).get('vin_voltage_mV',0)),
                    rpi_arbitrator={k:x.get('rpi_arbitrator',{}).get(k) for k in
                        ('actual_serial_output','requested_mode','joined_drive','joined_mode','phone_link_fresh','exact_reason')})
            elif channel=='pose':
                shadow=x.get('pose',{})
                x=dict(calibration=x.get('calibration'),pose={k:shadow.get(k) for k in ('heading_deg','heading_anchor_age_s','quality')},
                    heading_prediction_mode=x.get('heading_prediction_mode'))
            elif channel=='encoders':x={k:x.get(k) for k in ('side','reported_speed_mps','delta_ticks')}
            rows.append((t,x))
    rows.sort(key=lambda r:r[0]);return rows,count

def main():
    root,out=analysis.ROOT,analysis.OUT
    data=json.loads((out/'analysis.json').read_text(encoding='utf-8'));a,b=data['start_epoch'],data['end_epoch']
    pp=[]
    for row in csv.DictReader(next(root.glob('phase1_pursuit_*.csv')).open(encoding='utf-8')):
        t=analysis.number(row['timestamp'])
        if t is not None:pp.append((t,row))
    pose_rows=[];status_rows=[];gps_rows=[];wheel_rows={s:[] for s in 'LR'};previous_ms={s:None for s in 'LR'}
    for ch,rows in (('pose',pose_rows),('status',status_rows),('gnss',gps_rows),('encoders',None)):
        for p in sorted(root.glob('telemetry_*/'+ch+'.jsonl')):
            for line in p.open(encoding='utf-8'):
                r=json.loads(line);x=r['payload'];t=analysis.epoch(x.get('utc',r['utc']))
                if not a-1<=t<=b:continue
                if ch=='pose':rows.append((t,x.get('navigation',{})))
                elif ch=='gnss':rows.append((t,dict(lat=x.get('lat'),lon=x.get('lon'))))
                elif ch=='encoders':
                    side=x['side'];old=previous_ms[side];previous_ms[side]=x['device_ms']
                    interval=None if old is None else ((x['device_ms']-old)&0xffffffff)/1000
                    speed=x['computed_delta_m']/interval if interval and 0<interval<=.5 and x.get('contiguous') and x.get('scale_calibrated') else None
                    wheel_rows[side].append((t,dict(speed=speed)))
                else:
                    arb=x.get('rpi_arbitrator',{})
                    rows.append((t,dict(actual=arb.get('actual_serial_output'),speed=arb.get('joined_drive'),
                        guidance=arb.get('operator_guidance'),target=x.get('steering',{}).get('setpoint'))))
    for rows in (pose_rows,status_rows,gps_rows,*wheel_rows.values()):rows.sort(key=lambda r:r[0])
    lookup,pose,status,gps=map(analysis.index,(pp,pose_rows,status_rows,gps_rows))
    wheels={s:analysis.index(rows) for s,rows in wheel_rows.items()}
    # Same origin selection as shared builder, once-anchored comparison is distinct.
    origin=None
    for p in sorted(root.glob('telemetry_*/imu.jsonl')):
        for line in p.open(encoding='utf-8'):
            r=json.loads(line);x=r['payload'];t=analysis.epoch(x.get('utc',r['utc']))
            if a<=t<=b and x.get('gnss_lat') is not None:
                origin=(x['gnss_lat'],x['gnss_lon']);break
        if origin:break
    lat0,lon0=origin;scale=111320*math.cos(math.radians(lat0))
    def enrich(t):
        c,n,st=lookup(t),pose(t),status(t)
        lat,lon=n.get('lat'),n.get('lon');raw=gps(t)
        separation=analysis.distance(n,raw) if all(v.get(k) is not None for v in (n,raw) for k in ('lat','lon')) else None
        return dict(routeCte=analysis.number(c.get('route_cross_track_err_m')),
            lookaheadCte=analysis.number(c.get('cross_track_err_m')),progress=analysis.number(c.get('path_progress_m')),
            headingSource=c.get('heading_source'),positionSource=n.get('position_source'),poseSupported=n.get('supported'),poseReason=n.get('reason'),
            positionAssisted=n.get('position_assisted'),headingAssisted=n.get('heading_assisted'),
            positionSeparation=separation,wheelL=wheels['L'](t).get('speed'),wheelR=wheels['R'](t).get('speed'),
            navLat=lat,navLon=lon,navX=(lon-lon0)*scale if lon is not None else None,navY=(lat-lat0)*110540 if lat is not None else None,
            supportValue=int(n.get('supported') is True),positionAssistValue=int(n.get('position_assisted') is True),headingAssistValue=int(n.get('heading_assisted') is True),
            assistedElapsed=n.get('assisted_elapsed_s'),allowanceLimit=5.,measurementAge=n.get('heading_measurement_age_s'),
            autoSpeed=st.get('speed') if st.get('actual')=='AUTO_MPS' else 0.,proposedSpeed=analysis.number(c.get('speed_cmd_mps')),
            steerProposal=analysis.number(c.get('steer_normalized')),steerTarget=st.get('target'),operatorGuidance=st.get('guidance'),
            controllerReason=c.get('wait_reason') or c.get('reacquire_detail'))
    route=[[float(v) for v in line.split()] for line in next(root.glob('shutdown_evidence_*/mission/mission.txt')).read_text(encoding='utf-8').splitlines()]
    events=[dict(utc=x['time'],category='operator',label=f"Phone {x['from_mode']} → {x['to_mode']}") for x in data['phone_modes']]
    events += [dict(utc=x['time'],category='stop',label=f"AUTO STOP {x['category']}: {x['reason']}") for x in data['actual_auto_stops']]
    events += [dict(utc=x['start'],category='assistance',label=f"Degradation {x['id']}: {' / '.join(x['types'])}") for x in data['sensor_episodes']]
    events += [dict(utc=x['time'],category='controller',label='Route recovery BLOCKED: '+x['detail']) for x in data['controller_changes'] if x['state']=='BLOCKED']
    def extra(summary):
        assert abs(summary['origin'][0]-lat0)<1e-10 and abs(summary['origin'][1]-lon0)<1e-10
        return dict(route=[[(r[1]-lon0)*scale,(r[0]-lat0)*110540] for r in route])
    result=shared.build(root,out,a,b,run_date='2026-12-02',operator_notes=[],extra_events=events,
        template_path=shared.HERE/'tractor-sensor-replay-template-20261202.html',sample_enricher=enrich,payload_extra=extra,
        replay_label='Assisted-position boundary AUTO and Manual',replay_filename='replay_20261202_assisted_boundary_auto.html',
        stream_imu=True,channel_loader=lean_load,playback_interval=.2,
        additional_sources=[Path(__file__),shared.HERE/'analyze_assisted_boundary_20261202.py',out/'analysis.json',root.parent/'archive_verification.json',*root.glob('phase1_*')])
    (out/'archive_verification.json').write_bytes((root.parent/'archive_verification.json').read_bytes())
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
