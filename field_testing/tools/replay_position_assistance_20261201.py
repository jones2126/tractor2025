"""2026-12-01 causal production-model replay; Fixed GNSS withheld for 4.9 s.

No hardware, sockets, calibration fitting or runtime mutations. Raw captures
and manifests remain unchanged. Reference interpolation is for scoring only.
"""
import argparse,bisect,datetime as dt,json,math,statistics
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tractor_rpi.position_model import PoseModel
from tractor_rpi.calc_publish_position import load_scales
from tractor_rpi.tools.export_telemetry_run import verify

def epoch(s):return dt.datetime.fromisoformat(s).timestamp()

def run(root,out,start,end):
    verified={p.name:verify(p) for p in sorted(root.glob('telemetry_*'))}
    begin,finish=epoch(start),epoch(end)
    events=[];reference=[];seen=set()
    def add(t,source,kind,data,utc):
        events.append(dict(mono=t,utc=utc,source=source,kind=kind,data=data))
    for channel in ('gnss','imu','encoders','events'):
        for path in sorted(root.glob('telemetry_*/'+channel+'.jsonl')):
            for line in path.open(encoding='utf-8'):
                outer=json.loads(line);x=outer['payload'];u=x.get('utc',outer['utc']);t=epoch(u)
                if not begin-8<=t<=finish+1:continue
                if channel=='gnss':
                    for kind,key in (('gga','timestamp'),('heading','relposned_timestamp')):
                        source=x.get(key)
                        if not source or (kind,source) in seen:continue
                        # `timestamp` is shared by heading/GGA: use arrival of
                        # changed position/fix fields for a reconstructed GGA.
                        if kind=='gga':
                            signature=(x.get('lat'),x.get('lon'),x.get('fix_quality'),x.get('diff_age'))
                            if signature==getattr(run,'last_gga',None):continue
                            run.last_gga=signature
                            at=t
                            data={k:x[k] for k in ('lat','lon','fix_quality','hdop','diff_age')}
                            reference.append((at,x['lat'],x['lon'],x['fix_quality']))
                        else:
                            at=epoch(source)
                            data=dict(headValid=x['headValid'],carrier=x['carrier'],iTOW_ms=x['relposned_itow_ms'],
                                length_m=x['relpos_length_m'],accHead_deg=x['relpos_heading_accuracy_deg'],
                                gnssFixOK=x['relpos_gnss_fix_ok'],diffSoln=x['relpos_diff_solution'],
                                relPosValid=x['relpos_valid'],isMoving=x['relpos_moving'],
                                refPosMiss=x['relpos_ref_pos_miss'],refObsMiss=x['relpos_ref_obs_miss'],
                                relPosNormalized=x['relpos_normalized'],heading_deg=x['heading_deg'])
                        seen.add((kind,source));add(at,'base' if kind=='gga' else 'heading',kind,data,source)
                elif channel=='imu' and x.get('phase')=='observation':
                    gyro=tuple(x[k] for k in ('gyro_x_corrected_dps','gyro_y_corrected_dps','gyro_z_corrected_dps'))
                    add(t,'imu','sample',((0,)*6,gyro,(0.,0.,1.)),u)
                elif channel=='encoders':add(t,x['side'],'sample',{k:x[k] for k in ('device_ms','position','delta_ticks','total_rot','reported_speed_mps','reported_delta_m','raw')},u)
                elif channel=='events' and x.get('event') in ('encoder_err','encoder_warn','encoder_stale','encoder_parse_error'):
                    add(t,x['side'],x['event'][8:],x.get('data',{}),u)
    events.sort(key=lambda x:x['mono']);times=[e['mono'] for e in events]
    reference.sort();rt=[r[0] for r in reference]
    scales,cid=load_scales(Path('field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/encoder_calibration.json'))
    windows=[]
    for start_t in range(math.ceil(begin),math.floor(finish-5),10):
        model=PoseModel(lambda *a:None,scales,cid);model.bias=[0.,0.,0.]
        model.position_assistance_enabled=True;model.heading_anchor_interval_s=0.
        records=[];eligible=True;ready=False
        lo=bisect.bisect_left(times,start_t-7);hi=bisect.bisect_right(times,start_t+4.9)
        for event in events[lo:hi]:
            t=event['mono'];model.position_masked=t>=start_t
            if event['source']=='imu':model.apply_imu(event)
            elif event['source'] in ('base','heading'):model.apply_gps(event)
            else:model.apply_encoder(event)
            if event['source']!='imu':continue
            if t<start_t:
                ready=model.navigation(t)['position_assistance_ready'];continue
            # Retrospective reference eligibility never enters estimator input.
            raw=model.gps
            if raw['fix_quality']!='RTK Fixed' or not model.gps_quality(t)['heading_healthy']:eligible=False
            nav=model.navigation(t)
            if not nav['supported']:
                records.append(None);continue
            when=t-nav['odometry_age_s'];i=bisect.bisect_right(rt,when)-1
            if i<0 or i+1>=len(reference):continue
            a,b=reference[i:i+2]
            if a[3]!='RTK Fixed' or b[3]!='RTK Fixed' or b[0]-a[0]>.5:eligible=False;continue
            f=(when-a[0])/(b[0]-a[0]);lat=a[1]+f*(b[1]-a[1]);lon=a[2]+f*(b[2]-a[2])
            error=math.hypot((nav['lat']-lat)*110540,(nav['lon']-lon)*111320*math.cos(math.radians(lat)))
            records.append(error)
        good=[v for v in records if v is not None]
        windows.append(dict(start=dt.datetime.fromtimestamp(start_t,dt.timezone(dt.timedelta(hours=-5))).isoformat(),
            eligible=eligible and ready and bool(good),supported_fraction=len(good)/len(records) if records else 0,
            endpoint_error_m=good[-1] if good else None,max_error_m=max(good) if good else None))
    valid=[w for w in windows if w['eligible']]
    errors=sorted(w['endpoint_error_m'] for w in valid)
    result=dict(status='OFFLINE IMPLEMENTATION CHECK - NOT FIELD VALIDATED',source=str(root),verified_manifests=verified,
        calibration_id=cid,selection='4.9 s position masks every 10 s; existing calibration, no tuning; healthy Fixed reference and heading required throughout',
        limitations=['GNSS snapshots reconstruct source arrivals, not raw receiver epochs. Shared timestamp field prevents exact independent GGA timing.',
            'Position is compared at the common wheel sample time; no wheel extrapolation.',
            'Fixed GNSS is the comparison reference, not surveyed truth; antenna lever arm and wheel slip remain unmodelled.',
            'Reported sample windows are not independent field trials.'],
        windows=windows,eligible_windows=len(valid),candidate_windows=len(windows),
        endpoint_median_m=statistics.median(errors) if errors else None,
        endpoint_p95_m=errors[math.ceil(.95*len(errors))-1] if errors else None,
        endpoint_max_m=max(errors) if errors else None,
        minimum_supported_fraction=min(w['supported_fraction'] for w in valid) if valid else None)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('windows','verified_manifests')},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('output',type=Path);p.add_argument('--start',required=True);p.add_argument('--end',required=True)
    a=p.parse_args();run(a.root,a.output,a.start,a.end)
