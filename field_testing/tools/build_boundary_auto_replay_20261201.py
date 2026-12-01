"""2026-12-01: recorded boundary Auto/Manual replay using established sensor UI."""
from pathlib import Path
import csv,json,math
import build_tractor01_sensor_replay_20261128 as shared
import analyze_boundary_auto_20261201 as analysis

def number(value):
    try:return float(value)
    except (ValueError,TypeError):return None

def main():
    root=analysis.ROOT;out=analysis.OUT
    data=json.loads((out/'analysis.json').read_text())
    a=analysis.epoch('2026-12-01T14:30:00-05:00');b=analysis.epoch('2026-12-01T14:48:00-05:00')
    pp=[]
    for r in csv.DictReader(next(root.glob('phase1_pursuit_*.csv')).open()):
        t=number(r['timestamp'])
        if t is not None:pp.append((t,r))
    lookup=analysis.index(pp)
    statuses,_=shared.load(root,'status',a,b);poses,_=shared.load(root,'pose',a,b)
    status,pose=shared.lookup(statuses),shared.lookup(poses)
    def enrich(t):
        p=lookup(t);st=status(t);arb=st.get('rpi_arbitrator',{});ob=pose(t);nav=ob.get('navigation',{})
        return dict(routeCte=number(p.get('route_cross_track_err_m')),lookaheadCte=number(p.get('cross_track_err_m')),
            progress=number(p.get('path_progress_m')),headingSource=p.get('heading_source'),
            assistedElapsed=nav.get('assisted_elapsed_s'),measurementAge=nav.get('heading_measurement_age_s'),
            autoSpeed=arb.get('joined_drive') if arb.get('actual_serial_output')=='AUTO_MPS' else 0.,
            proposedSpeed=number(p.get('speed_cmd_mps')),steerProposal=number(p.get('steer_normalized')),
            steerTarget=st.get('steering',{}).get('setpoint'),controllerReason=p.get('wait_reason') or p.get('reacquire_detail'))
    route=[[float(x) for x in line.split()] for line in next(root.glob('shutdown_evidence_*/mission/mission.txt')).read_text().splitlines()]
    def extra(s):
        lat,lon=s['origin'];scale=111320*math.cos(math.radians(lat))
        return dict(route=[[(r[1]-lon)*scale,(r[0]-lat)*110540] for r in route])
    events=[dict(utc=x['time'],category='operator',label=f"Phone received {x['from_mode']} → {x['to_mode']}") for x in data['phone_mode_changes']]
    events += [dict(utc=x['time'],category='stop',label=f"Auto STOP: {x['fix']} · {x['reason']}") for x in data['actual_auto_interruptions']]
    events += [dict(utc=x['time'],category='controller',label='Reacquisition BLOCKED: '+x['reason']) for x in data['controller_changes'] if x['state']=='BLOCKED']
    summary=shared.build(root,out,a,b,run_date='2026-12-01',operator_notes=[],extra_events=events,
        template_path=shared.HERE/'tractor-sensor-replay-template-20261201.html',sample_enricher=enrich,payload_extra=extra,
        replay_label='Boundary Auto and Manual return',replay_filename='replay_20261201_boundary_auto.html',
        additional_sources=[Path(__file__),shared.HERE/'analyze_boundary_auto_20261201.py',
                            shared.HERE/'write_boundary_auto_report_20261201.py',out/'analysis.json',
                            root.parent/'archive_verification.json',*root.glob('phase1_*')])
    (out/'archive_verification.json').write_bytes((root.parent/'archive_verification.json').read_bytes())
    (out/'README.md').write_text('''# December 1 boundary Auto replay

Open replay_20261201_boundary_auto.html locally; all data embedded. Grey dashed
line is the complete mission; colored trail is recorded GNSS. Search events for
STOP, phone mode or BLOCKED. All times Eastern. Route CTE, proposed steering,
selected Auto speed, actual/requested mode, IMU/GNSS and sensor health share a
cursor. Manual-return CTE values are not Auto tracking performance. Controller
proposals can continue while the bridge correctly holds Pause or uses Manual.
See REPORT.md and analysis.json for exact mode selections and causal evidence.
''')
    from write_boundary_auto_report_20261201 import main as write_report
    write_report()
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
