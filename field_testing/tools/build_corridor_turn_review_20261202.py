"""2026-12-02: first corridor geometry/recovery diagnostic, no route changes."""
from pathlib import Path
import sys,csv,json,math,hashlib,bisect,statistics
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
import analyze_assisted_boundary_20261202 as previous

OUT=previous.BASE/'analysis/20261202_first_corridor_turn'
ROOT=previous.ROOT
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def angle(a,b):return (a-b+180)%360-180
def circle3(a,b,c):
    ax,ay=a;bx,by=b;cx,cy=c
    det=2*(ax*(by-cy)+bx*(cy-ay)+cx*(ay-by))
    if abs(det)<1e-10:return None
    aa=ax*ax+ay*ay;bb=bx*bx+by*by;cc=cx*cx+cy*cy
    x=(aa*(by-cy)+bb*(cy-ay)+cc*(ay-by))/det
    y=(aa*(cx-bx)+bb*(ax-cx)+cc*(bx-ax))/det
    return dict(x=x,y=y,radius=math.hypot(x-ax,y-ay))

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    earlier=previous.BASE/'analysis/20261202_assisted_boundary_auto'
    result=json.loads((earlier/'analysis.json').read_text(encoding='utf-8'))
    package=previous.BASE/'mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED'
    manifest=json.loads((package/'manifest.json').read_text(encoding='utf-8'))
    mission=next(ROOT.glob('shutdown_evidence_*/mission/mission.txt'))
    assert hashlib.sha256(mission.read_bytes().replace(b'\r\n',b'\n')).hexdigest()==manifest['route_sha256']
    assert mission.read_bytes().replace(b'\r\n',b'\n')==(package/'mission.txt').read_bytes().replace(b'\r\n',b'\n')
    rows=[list(map(float,line.split())) for line in mission.read_text(encoding='utf-8').splitlines()]
    audit_path=Path(manifest['audit_source']);assert hashlib.sha256(audit_path.read_bytes().replace(b'\r\n',b'\n')).hexdigest()==manifest['audit_sha256']
    audit=list(csv.DictReader(audit_path.open(encoding='utf-8-sig')))
    cusp=1907;lat0,lon0=rows[cusp][:2];sx=111320*math.cos(math.radians(rows[0][0]));sy=110540
    xy=[((r[1]-lon0)*sx,(r[0]-lat0)*sy) for r in rows];arc=[0.]
    for a,b in zip(xy,xy[1:]):arc.append(arc[-1]+math.dist(a,b))
    geometry=[]
    for i in range(1,len(rows)-1):
        if not 355<=arc[i]<=405:continue
        a,b,c=xy[i-1:i+2];v=(b[0]-a[0],b[1]-a[1]);w=(c[0]-b[0],c[1]-b[1])
        turn=math.degrees(math.atan2(v[0]*w[1]-v[1]*w[0],v[0]*w[0]+v[1]*w[1]));fit=circle3(a,b,c)
        geometry.append(dict(index=i,waypoint=i+1,x=b[0],y=b[1],progress=arc[i],phase=audit[i]['phase'],
            join_deg=turn,cusp=abs(turn)>150,radius=None if abs(turn)>150 else fit['radius'] if fit else None,
            yaw_compass=(90-math.degrees(rows[i][2]))%360,lookahead=rows[i][3],speed=rows[i][4]))
    local=[g for g in geometry if 378<=g['progress']<=383 and not g['cusp'] and g['radius'] is not None]
    pairs=[]
    for i in range(1,min(cusp,len(rows)-cusp-1)+1):
        separation=math.dist(xy[cusp-i],xy[cusp+i])
        if separation>=.002:break
        pairs.append(dict(before=cusp-i+1,after=cusp+i+1,separation_m=separation))
    fitted=circle3(xy[1900],xy[1903],xy[1906])
    start=previous.epoch('2026-12-02T12:35:30-05:00');end=previous.epoch('2026-12-02T13:00:15-05:00')
    pp=[]
    for r in csv.DictReader(next(ROOT.glob('phase1_pursuit_*.csv')).open(encoding='utf-8')):
        t=previous.number(r['timestamp'])
        if t is not None and start<=t<=end:pp.append((t,r))
    statuses=[];imus=[];wheel={s:[] for s in 'LR'};oldms={s:None for s in 'LR'}
    for ch in ('status','imu','encoders'):
        for p in sorted(ROOT.glob('telemetry_*/'+ch+'.jsonl')):
            for line in p.open(encoding='utf-8'):
                r=json.loads(line);x=r['payload'];t=previous.epoch(x.get('utc',r['utc']))
                if not start-1<=t<=end:continue
                if ch=='status':
                    arb=x.get('rpi_arbitrator',{});st=x.get('steering',{})
                    statuses.append((t,dict(actual=arb.get('actual_serial_output'),requested=arb.get('requested_mode'),
                        selected=arb.get('joined_drive'),reason=arb.get('exact_reason'),
                        steerActual=st.get('current'),steerTarget=st.get('setpoint'),pwm=st.get('pwm'))))
                elif ch=='imu':imus.append((t,x.get('gyro_z_corrected_dps')))
                else:
                    side=x['side'];old=oldms[side];oldms[side]=x['device_ms'];dt=None if old is None else ((x['device_ms']-old)&0xffffffff)/1000
                    ticks_m=11324.463159335863 if side=='L' else 11303.42226070444
                    speed=x['delta_ticks']/ticks_m/dt if dt and 0<dt<=.5 and x.get('contiguous') else None
                    wheel[side].append((t,dict(speed=speed)))
    statuses.sort();imus.sort();st_at=previous.index(statuses);wh={s:previous.index(sorted(v)) for s,v in wheel.items()};it=[r[0] for r in imus]
    samples=[];bucket=None;oldkey=None
    def n(r,k):return previous.number(r.get(k))
    for t,r in pp:
        st=st_at(t);key=(st.get('actual'),st.get('requested'),r['reacquire_state'])
        b=int(t*5)
        if b==bucket and key==oldkey:continue
        bucket=b;oldkey=key
        lat,lon=n(r,'lat'),n(r,'lon');tx,ty=(n(r,'target_lon')-lon0)*sx,(n(r,'target_lat')-lat0)*sy
        x,y=(lon-lon0)*sx,(lat-lat0)*sy;head=n(r,'heading_compass_deg');ha=math.radians(90-head)
        dx,dy=tx-x,ty-y;relative_forward=dx*math.cos(ha)+dy*math.sin(ha);lateral=-dx*math.sin(ha)+dy*math.cos(ha)
        chord=math.hypot(dx,dy);curvature=2*lateral/max(.05,chord)**2
        rates=[v for _,v in imus[bisect.bisect_left(it,t-.25):bisect.bisect_right(it,t)] if v is not None]
        wz=statistics.mean(rates) if rates else None;ws=[wh[s](t).get('speed') for s in 'LR'];speed=sum(ws)/2 if all(v is not None for v in ws) else None
        actual_radius=abs(speed/math.radians(wz)) if st.get('actual')=='AUTO_MPS' and wz is not None and abs(wz)>=3 and speed is not None and abs(speed)>=.1 else None
        delta=n(r,'delta_deg');cmd_radius=abs(1.27/math.tan(math.radians(delta))) if delta is not None and abs(delta)>.01 else None
        samples.append(dict(time=previous.local(t),epoch=t,t=t-start,x=x,y=y,heading=head,targetX=tx,targetY=ty,
            targetWaypoint=int(r['waypoint_idx'])+1,progress=n(r,'path_progress_m'),routeCte=n(r,'route_cross_track_err_m'),
            lookaheadError=n(r,'cross_track_err_m'),targetForward=relative_forward,targetLateral=lateral,chord=chord,
            requiredRadius=abs(1/curvature) if abs(curvature)>1e-6 else None,commandRadius=cmd_radius,
            actualRadius=actual_radius,gyroRate=wz,wheelSpeed=speed,steerProposal=n(r,'steer_normalized'),
            measuredSpeed=n(r,'actual_speed_mps'),delta=delta,reacquire=r['reacquire_state'],detail=r['reacquire_detail'],
            fix=r['fix_quality'],carrier=r['heading_carrier'],**st))
    data=dict(status='DRAFT - UNTESTED IN THE FIELD: diagnostic replay only; route unchanged',
        title='December 2 · first corridor stop and recovery',origin=[lat0,lon0],samples=samples,geometry=geometry,
        fittedArc=fitted,observedLeft=[1.174,1.226],observedRight=[1.067,1.079],referenceRadius=1.175,
        cusp=dict(index=cusp,waypoint=cusp+1,x=0,y=0,progress=arc[cusp],angle_deg=180.,speed=rows[cusp][4],lookahead=rows[cusp][3]),
        retracePairs=pairs,localArcRadius=previous.stats([g['radius'] for g in local]),
        events=[dict(time=x['time'],epoch=x['epoch'],label=f"{x['actual']} / {x['requested']} · {x['reason']}") for x in result['actual_output_changes'] if start<=x['epoch']<=end],
        source=dict(mission=str(mission),route_sha256=manifest['route_sha256'],audit_sha256=manifest['audit_sha256'],
            prior_verified_analysis_sha256=digest(earlier/'analysis.json'),builder_sha256=digest(Path(__file__)),
            template_sha256=digest(Path(__file__).with_name('corridor-turn-review-template-20261202.html')),
            pursuit_sha256=digest(next(ROOT.glob('phase1_pursuit_*.csv'))),
            hard_turn_review='obsidian_vault/02-testing/20261120-hard-turn-radius-and-imu-review.md'))
    (OUT/'geometry_analysis.json').write_text(json.dumps(data,indent=2)+'\n',encoding='utf-8',newline='\n')
    template=Path(__file__).with_name('corridor-turn-review-template-20261202.html').read_text(encoding='utf-8')
    page=template.replace('__DATA__',json.dumps(data,separators=(',',':'),allow_nan=False).replace('<','\\u003c'))
    (OUT/'replay_20261202_first_corridor_turn.html').write_text(page,encoding='utf-8',newline='\n')
    report='''# First corridor stop: waypoint geometry and recovery

Review December 2, 2026. **DRAFT - UNTESTED IN THE FIELD diagnostic replay only.**
The original route, controller, firmware, safety checks and field authorization are unchanged.

## Finding

Al's hypothesis is supported in a specific way: the ordered mission contains an
**instantaneous 180-degree direction reversal at file waypoint1908 (zero-based
index1907), progress380.856855m**, with positive1.0m/s and a2.0m arc-length
lookahead. A forward-moving tractor cannot exactly follow this same-point cusp
with any finite smooth turning radius. It is not merely a normal circle whose
radius is a little too small. This is a route-geometry defect for exact forward
tracking, not an isolated GNSS degradation event.

After the cusp, **61 consecutive mirrored waypoint pairs** coincide within2mm,
retracing approximately12.2m of the incoming path in reverse order. The mission
does not include the forward turnaround needed to connect those directions.
This is derived from waypoint coordinates, not just a discontinuity in stored yaw.

## Radius comparison

| Quantity | Result | Meaning |
|---|---:|---|
| Nearby non-cusp 3-point route radius, progress378–383m | min1.938 / median1.993 / max3.175m | Local smooth curvature; not cusp feasibility |
| Circle through three nearby incoming-arc points | 1.998m | Approximate2m planned arc |
| Observed November19 hard-left antenna paths | 1.174–1.226m | Historical evidence, not a commissioned planning minimum |
| Observed November19 hard-right antenna paths | 1.067–1.079m | Same reference/clearance limitations |
| Cusp at WP1908 | No finite continuous forward radius | Exact route must change or require a separately supported maneuver |

The ordinary2m arcs are wider than the observed hard-turn antenna paths. That
alone does not certify driveability at1m/s, actuator response or whole-vehicle
clearance. It does show why describing this simply as “the whole turn radius
was too tight” misses the more serious reversal.

## What Pure Pursuit encountered

The controller looks2m ahead **along route arc length**. Across an out-and-back
cusp, a point2m later along the route can be physically very close to, or behind,
the tractor. The actual target chord therefore collapses even while configured
lookahead remains2m. The pursuit construction is curvature=2*lateral/chord².
It requests a very tight curve as the chord shrinks, then the steering clamp
limits the proposal. Stored target yaw is not used by compute_steering; target
coordinates and current heading determine the proposal.

| Recorded time Eastern | Target chord | Target forward component | Pursuit radius before clamp | Steer proposal | Route CTE / lookahead error |
|---|---:|---:|---:|---:|---:|
|12:35:49.845|0.274m|+0.074m|0.142m|+1.000|0.256 / 0.263m|
|12:35:50.045|0.414m|-0.333m (behind)|0.348m|+1.000|0.273 / 0.246m|
|12:35:51.046|1.977m|-1.737m (behind)|2.071m|+0.883|0.096 / 0.944m|
|12:35:51.998|2.692m|-1.568m (behind)|1.656m|+1.000|0.980 / 2.188m|

Times in this table are selected recorded pursuit snapshots, not interpolated
claims about exact actuator response. Bridge's first actual Pause was
**12:35:51.995**. Around the tightest sampled demand, steering target was885
while feedback was687 and PWM198: the actuator was responding, but it could
not realize an instantaneous heading reversal. This does not independently
diagnose actuator failure or prove a different controller would complete the turn.

The nominal clamped bicycle radius is about1.768m from wheelbase1.27m and
max-steer0.623rad. This is a controller model, not an experimentally calibrated
rear-axle radius. Historical measured radii belong to the GNSS antenna; do not
equate the two reference points or use either as full deck/tractor clearance.

## Stop and recovery

The bridge stopped on legacy **abs(lookahead lateral error)>2m**, while RTK
position and GNSS heading were confirmed. True route-distance CTE at the joined
stop snapshot was0.980m, not2.188m. During coast-down/Pause it later reached
roughly1.54m; controller proposals continued even though bridge output was Pause.

Actual AUTO resumed **12:59:51.693**, consistent with Al seeing AUTO around
12:59:54. At snapshot12:59:51.716 heading316.5°, target forward1.992m,
routeCTE0.548m and lookahead error1.455m. At12:59:54.019 heading264.4°,
routeCTE0.048m and lookahead error0.279m. Manual repositioning put the tractor
on the outgoing side with a usable forward target. It did not demonstrate a
successful forward AUTO traversal of the original same-point cusp.

The November11 report also ended at progress380.857m/waypoint index1917 and
recorded corridor interruptions. This is corroborating repeated location evidence;
this review does not reclassify every November11 raw stop.

## How to use the replay

Open replay_20261202_first_corridor_turn.html offline. It starts eight seconds
before the first stop. Use **Approach stop** and **AUTO recovery** to avoid
watching the entire24-minute wait. Window Whole event retains the full interval.
Play1x/5x/10x, scrub, select events, zoom, drag to pan, follow tractor and
toggle waypoint labels/radius circles. Current target waypoint and line, target
forward/lateral components, CTE, heading, authority, steering feedback and radius
constructions are synchronized. Labels use **one-based file waypoint numbers**;
the controller log's waypoint_idx is zero-based (1917 means file waypoint1918).

Blue = incoming ordered route, orange = outgoing retrace, grey = later route;
green actual trace = AUTO, purple = Manual, muted = Pause. Orange dashed circle
is a historical left-radius scale comparison, not a proposed return maneuver.
The graph separates route-distance CTE from lookahead lateral error. Questions
can be attached to the current timestamp and downloaded locally as JSON.

## Next design review, not changes implemented

1. Treat the cusp as a route-feasibility blocker. Preserve this original mission
   and review a new, continuous forward connector with actual available space,
   obstacle evidence, antenna reference and whole-tractor swept envelope.
2. Verify target points stay ahead and required curvature/steering rates remain
   feasible through the connector. Radius-only checks can miss a collinear reversal.
3. Separately agree whether the corridor supervisor should check route-distance
   CTE, lookahead lateral error or distinct conditions. Raising/removing the legacy
   threshold alone would not repair this impossible ordered cusp.
4. Validate a revised route offline before a separately reviewed field package.
   No automatic return path, reverse capability or larger recovery window is added here.

## Provenance and verification

Captured mission is normalized-byte-identical to the current package and its
SHA256b47660b4c74d5e26ca5d9448f069fd7193c068cf62e3c0b62d5c083d9aed4d64.
Audit hash also verified. geometry_analysis.json records source hashes, all local
waypoint metrics, mirrored pairs and7436 replay samples from12:35:30–13:00:15.
The full December2 archive,107 daily hashes and seven segment manifests were
verified in the parent mission review. Raw evidence is unchanged.
Offline mock-DOM/canvas checks exercise controls,1x/5x/10x playback, pan, circle
isometry and notes export. This is not screenshot QA or a physical maneuver test.

References:
- ../20261202_assisted_boundary_auto/REPORT.md
- ../20261111_phone_outer_perimeter_replay/REPORT.md
- obsidian_vault/02-testing/20261120-hard-turn-radius-and-imu-review.md
- tractor_rpi/pure-pursuit/pure_pursuit_controller_20261022.py
'''
    (OUT/'REPORT.md').write_text(report,encoding='utf-8',newline='\n')
    (OUT/'README.md').write_text('# First corridor turn review\n\nOpen replay_20261202_first_corridor_turn.html locally.\nUse Approach stop and AUTO recovery. Read REPORT.md for the180-degree cusp,\nturn-radius comparison, target collapse and interpretation limits.\nDiagnostic only; no route or production code changes.\n',encoding='utf-8',newline='\n')
    (OUT/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.name+'\n' for p in sorted(OUT.iterdir()) if p.is_file() and p.name!='SHA256SUMS'),encoding='utf-8',newline='\n')
    print(json.dumps(dict(samples=len(samples),cusp=data['cusp'],arc=data['localArcRadius'],retrace_pairs=len(pairs),fitted=fitted),indent=2))

if __name__=='__main__':main()
