"""Replay recorded IMU with GNSS heading withheld, retaining truth (2026-11-25)."""
import argparse
import json
import math
from pathlib import Path
import statistics

from tractor_rpi.position_model import PoseModel


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    heading_flags={}
    for p in sorted(args.run.glob('telemetry_*/gnss.jsonl')):
        for line in p.open():
            g=json.loads(line)['payload']
            if g.get('relposned_timestamp'):
                heading_flags[g['relposned_timestamp']] = (
                    g.get('relpos_diff_solution'),g.get('relpos_moving'))
    rows=[]
    for p in sorted(args.run.glob('telemetry_*/imu.jsonl')):
        for line in p.open():
            outer=json.loads(line);r=outer['payload']
            if r.get('phase')=='observation' and r.get('gyro_z_corrected_dps') is not None:
                rows.append((outer.get('source',{}).get('session'),r))
    results=[];next_start=-math.inf
    for idx,(session,start) in enumerate(rows):
        t0=start['monotonic_s']
        if t0<next_start:continue
        next_start=t0+20
        m=PoseModel(lambda *a:None)
        def load(r):
            t=r['monotonic_s']
            for k in m.gps:
                if 'gnss_'+k in r:m.gps[k]=r['gnss_'+k]
            # These two flags are absent from the older IMU CSV-compatible row.
            # Join only the exact same decoded heading timestamp, not a future fix.
            flags=heading_flags.get(r.get('gnss_relposned_timestamp'),(None,None))
            m.gps['relpos_diff_solution'],m.gps['relpos_moving']=flags
            m.gps_times={'position':t-r['gnss_position_age_s'],
                         'heading':t-r['gnss_heading_age_s']}
        try:load(start)
        except (KeyError,TypeError):continue
        if not all(m.gps_quality(t0)[k] for k in ('position_healthy','heading_healthy')):continue
        m.bias=[0.,0.,0.];m.imu_start=t0-20;m.last_imu=t0
        m.heading=m.gps['heading_deg'];m.heading_anchor=t0
        m.yaw.previous_rate=start['gyro_z_corrected_dps']
        m.navigation(t0);m.heading_masked=True
        errors=[];valid=True;expiry=False
        for next_session,r in rows[idx+1:]:
            t=r['monotonic_s']
            if t-t0>10.1:break
            if next_session!=session:valid=False;break
            try:load(r)
            except (KeyError,TypeError):valid=False;break
            # Validate hidden GNSS truth independently, with no future samples.
            m.heading_masked=False
            truth=all(m.gps_quality(t)[k] for k in ('position_healthy','heading_healthy'))
            m.heading_masked=True
            if not truth:valid=False;break
            gyro=tuple(r['gyro_'+axis+'_corrected_dps'] for axis in 'xyz')
            m.apply_imu(dict(mono=t,utc=r['utc'],data=((0,)*6,gyro,(0.,0.,1.))))
            nav=m.navigation(t)
            if t-t0<9.9 and not nav['supported']:valid=False;break
            if nav['supported']:
                errors.append(abs((nav['heading_deg']-m.gps['heading_deg']+180)%360-180))
            elif nav['assisted_elapsed_s']>=10:expiry=True
        if valid and errors and expiry:
            results.append(dict(session=session,start_monotonic_s=t0,
                                max_abs_error_deg=max(errors),mean_abs_error_deg=statistics.mean(errors),
                                expired_at_ten_seconds=True))
    report=dict(status='OFFLINE REPLAY ONLY - NOT FIELD VALIDATION',
                method='10 s heading masks, corrected recorded gyro, preceding GNSS truth, same producer session, continuously healthy GNSS reference; gaps rejected',
                valid_windows=len(results),windows=results,
                worst_error_deg=max((r['max_abs_error_deg'] for r in results),default=None))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='windows'},indent=2))
    if not results:raise SystemExit('No complete valid replay windows')


if __name__=='__main__':main()
