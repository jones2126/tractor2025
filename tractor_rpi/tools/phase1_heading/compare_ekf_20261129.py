"""2026-11-29 offline, causal heading comparisons; no motion or device access.

Fixed candidate settings are declared before scoring. Square 1 is excluded from
synthetic-mask scoring; native GNSS/gyro history before each loss is available.
Geometry is nominal, not fitted to the scoring intervals. No calibrated EKF
uncertainty or field acceptance is claimed.
"""
from pathlib import Path
import argparse
import bisect
import datetime as dt
import json
import math
import statistics
from tractor_rpi.position_model import HeadingEKFObservation
from tractor_rpi.tools.export_telemetry_run import verify


def wrap(x):
    return (x+180) % 360-180


def load(root, channel):
    result=[]
    for path in sorted(root.glob('telemetry_*/'+channel+'.jsonl')):
        for line in path.open():
            outer=json.loads(line)
            if '2026-11-28T18:23:00' <= outer['utc'] <= '2026-11-28T18:38:00':
                result.append(outer)
    return result


def heading_good(r, flags):
    return (r.get('gnss_headValid') is True and r.get('gnss_carrier')=='fixed'
            and r.get('gnss_relpos_valid') is True and r.get('gnss_relpos_gnss_fix_ok') is True
            and flags==(True,True) and r.get('gnss_relpos_ref_pos_miss') is False
            and r.get('gnss_relpos_ref_obs_miss') is False
            and not r.get('gnss_fatal_error')
            and 0 <= r.get('gnss_heading_age_s',99) <= 1
            and .8 <= r.get('gnss_relpos_length_m',0) <= 1.3
            and 0 <= r.get('gnss_relpos_heading_accuracy_deg',99) <= 1)


def run(root, output):
    manifests={p.name:verify(p) for p in sorted(root.glob('telemetry_*'))}
    imu=[x for x in load(root,'imu') if x['payload'].get('phase')=='observation']
    gps=load(root,'gnss');wheels=load(root,'encoders');status=load(root,'status')
    flags={x['payload']['relposned_timestamp']:(x['payload'].get('relpos_diff_solution'),x['payload'].get('relpos_moving')) for x in gps}
    status_times=[x['monotonic_s'] for x in status]
    byside={s:sorted([x for x in wheels if x['payload']['side']==s],key=lambda x:x['payload']['monotonic_s']) for s in 'LR'}
    wheel_times={s:[x['payload']['monotonic_s'] for x in byside[s]] for s in 'LR'}
    for s,records in byside.items():
        previous=None
        for x in records:
            p=x['payload'];x['_dt']=None if previous is None else ((p['device_ms']-previous)&0xffffffff)/1000
            previous=p['device_ms']
    scales={'L':11324.463159335863,'R':11303.42226070444}

    def model_rates(now, arrival):
        speeds={}
        for side in 'LR':
            times=wheel_times[side];records=byside[side]
            candidates=records[max(0,bisect.bisect_left(times,now-.6)-1):bisect.bisect_right(times,now)]
            distance=coverage=0.;latest=None
            for x in candidates:
                p=x['payload'];d=x['_dt'];end=p['monotonic_s']
                if x['monotonic_s']>arrival or not d or not 0<d<=.5 or not p['contiguous']:
                    continue
                overlap=max(0.,min(now,end)-max(now-.5,end-d))
                distance += p['delta_ticks']/scales[side]*overlap/d
                coverage += overlap;latest=end
            if latest is None or now-latest>.25 or coverage<.4:
                return None,None
            speeds[side]=distance/coverage
        wheel_rate=math.degrees((speeds['L']-speeds['R'])/.7366)
        index=bisect.bisect_right(status_times,arrival)-1
        steering_rate=None
        if index>=0:
            x=status[index];steer=x['payload'].get('steering',{});pot=steer.get('current')
            if arrival-x['monotonic_s']<=.25 and steer.get('age',99)<=.25 and pot is not None and 191<=pot<=885:
                normalized=(pot-525)/(360 if pot>=525 else 334)
                steering_rate=-math.degrees(sum(speeds.values())/2/1.27*math.tan(normalized*.623))
        return wheel_rate,steering_rate

    reference=json.loads((output/'heading_replay_report.json').read_text())
    first=imu[0]['payload'];offset=dt.datetime.fromisoformat(first['utc']).timestamp()-first['monotonic_s']
    def epoch(text):return dt.datetime.fromisoformat('2026-11-28T'+text+'-05:00').timestamp()
    intervals=[(epoch('13:29:21'),epoch('13:30:07')),(epoch('13:34:25'),epoch('13:36:23')),(epoch('13:36:47'),epoch('13:37:42'))]
    masks=[w['start_monotonic_s'] for w in reference['windows'] if any(a<=w['start_monotonic_s']+offset and w['start_monotonic_s']+offset+10<=b for a,b in intervals)]
    events=json.loads((output/'heading_events_transition1_square1_20261129.json').read_text())
    events=[e for e in events if e['interval']=='Transition 1']
    recoveries=[dt.datetime.fromisoformat('2026-11-28T'+e['recovery']+'-05:00').timestamp()-offset for e in events]
    report=dict(status='OFFLINE CANDIDATE - NOT VALIDATED FOR CONTROL',
                settings=HeadingEKFObservation.CONFIG,verified_manifests=manifests,
                nominal_geometry=dict(wheelbase_m=1.27,rear_track_m=.7366,max_steer_rad=.623),
                selection='Natural Transition 1 heading recoveries; synthetic 10 s masks selected by prior healthy-reference eligibility outside Square 1. Not tuned to these outcomes.',
                limitations=['GNSS is the accepted comparison reference, not surveyed truth.',
                             'Model geometry/noise/correlation are provisional.',
                             'Reference eligibility was selected retrospectively; numbers exclude degraded-reference windows.',
                             'Host timing and body-Z gyro projection remain uncorrected.'])
    names=['five_second_anchor','latest_native_gnss_anchor','ekf_gyro_gnss','ekf_with_nominal_models']
    for experiment in ['natural','synthetic_masks']:
        filters=[HeadingEKFObservation(),HeadingEKFObservation()]
        anchor=[None,None];anchor_yaw=[None,None];anchor_time=[None,None]
        anchor_count=[None,None];seen=None;last_model=-math.inf
        natural={};windows={t:{n:[] for n in names} for t in masks}
        details=[]
        for outer in imu:
            r=outer['payload'];now=r['monotonic_s'];yaw=r['relative_yaw_ccw_deg'];gyro=-r['gyro_z_corrected_dps']
            healthy=heading_good(r,flags.get(r.get('gnss_relposned_timestamp')))
            anchor_healthy=healthy and r['gnss_fix_quality']=='RTK Fixed' and 0<=r['gnss_position_age_s']<=1
            count=r['gnss_relposned_count']
            masked=experiment=='synthetic_masks' and any(t<=now<t+10 for t in masks)
            if r.get('timing_gap'):
                anchor=[None,None];anchor_yaw=[None,None];anchor_time=[None,None]
            for f in filters:f.observe_gyro(now,gyro)
            if now-last_model>=.2:
                wr,sr=model_rates(now,outer['monotonic_s'])
                filters[1].observe_models(now,wr,sr);last_model=now
            predictions=[None if a is None else (a-(yaw-ay))%360 for a,ay in zip(anchor,anchor_yaw)]
            predictions += [None if f.x is None else f.x[0] for f in filters]
            if experiment=='natural' and healthy:
                for index,t in enumerate(recoveries):
                    if index not in natural and now>=t-.03 and now-t<.25:
                        natural[index]=dict(event=index+1,utc=r['utc'],gnss_deg=r['gnss_heading_deg'],
                                           before_correction={n:dict(heading_deg=p,error_deg=None if p is None else wrap(p-r['gnss_heading_deg'])) for n,p in zip(names,predictions)})
            if experiment=='synthetic_masks' and healthy:
                for t in masks:
                    if t<=now<t+10:
                        for name,prediction in zip(names,predictions):
                            if prediction is not None:windows[t][name].append(abs(wrap(prediction-r['gnss_heading_deg'])))
                        if int((now-t)*10)!=int((now-r['dt_s']-t)*10):
                            details.append(dict(mask_start_monotonic_s=t,utc=r['utc'],truth_heading_deg=r['gnss_heading_deg'],**dict(zip(names,predictions))))
            # A new GNSS heading counts only once for the measurement filters.
            if anchor_healthy and not masked:
                for index in range(2):
                    due=(anchor[index] is None or (index==0 and now-anchor_time[index]>=5 and count!=anchor_count[index]) or (index==1 and count!=anchor_count[index]))
                    if due:anchor[index]=r['gnss_heading_deg'];anchor_yaw[index]=yaw;anchor_time[index]=now;anchor_count[index]=count
                if count!=seen:
                    for f in filters:f.observe_heading(now,r['gnss_heading_deg'],r['gnss_relpos_heading_accuracy_deg'])
            # Withheld GNSS is not injected after recovery unless it is a new update.
            seen=count
        if experiment=='natural':report['natural_events']=list(natural.values())
        else:
            scored=[]
            for t,values in windows.items():
                scored.append(dict(start_monotonic_s=t,utc=dt.datetime.fromtimestamp(t+offset,dt.timezone.utc).isoformat(),
                                   comparisons={n:dict(samples=len(v),mean_abs_error_deg=statistics.mean(v) if v else None,
                                                       max_abs_error_deg=max(v) if v else None) for n,v in values.items()}))
            report['synthetic_windows']=scored
            report['synthetic_summary']={n:dict(windows=len(scored),median_window_max_deg=statistics.median([x['comparisons'][n]['max_abs_error_deg'] for x in scored]),
                                              worst_window_max_deg=max(x['comparisons'][n]['max_abs_error_deg'] for x in scored)) for n in names}
            (output/'ekf_mask_prediction_samples_20261129.json').write_text(json.dumps(details,indent=2)+'\n')
    (output/'ekf_comparison_report_20261129.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(natural=report['natural_events'],synthetic_summary=report['synthetic_summary']),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();run(args.run,args.output)
