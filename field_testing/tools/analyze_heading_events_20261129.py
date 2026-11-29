"""2026-11-29: expand operator-selected GNSS heading event review; offline only."""
from pathlib import Path
import json,bisect,datetime as dt,csv,hashlib
ROOT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28')
OUT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay')
def load(channel):
 out=[]
 for p in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
  for line in p.open():
   x=json.loads(line)
   if '2026-11-28T18:28:30'<=x['utc']<='2026-11-28T18:33:15':out.append(x)
 return out
P=[x['payload'] for x in load('pose')];G=load('gnss');I=[x['payload'] for x in load('imu')];E=load('events')
gt=[x['monotonic_s'] for x in G];it=[x['monotonic_s'] for x in I];pt=[x['monotonic_s'] for x in P]
def raw(p):
 i=bisect.bisect_left(gt,p['monotonic_s']);x=min(G[max(0,i-1):i+1],key=lambda x:abs(x['monotonic_s']-p['monotonic_s']))
 assert abs(x['monotonic_s']-p['monotonic_s'])<.08
 return x['payload']
def imu(p):return I[bisect.bisect_right(it,p['monotonic_s'])-1]
def clock(utc):return dt.datetime.fromisoformat(utc).astimezone(dt.timezone(dt.timedelta(hours=-5))).strftime('%H:%M:%S.%f')[:-3]
def diff(a,b):return (a-b+180)%360-180
intervals=[('Transition 1','2026-11-28T18:29:21','2026-11-28T18:30:07'),('Square 1','2026-11-28T18:30:15','2026-11-28T18:32:44')]
all_events=[]
for name,a,b in intervals:
 result=[];i=0
 while i<len(P):
  if P[i]['pose']['quality']['heading_healthy']:i+=1;continue
  j=i+1
  while j<len(P) and not P[j]['pose']['quality']['heading_healthy']:j+=1
  if P[i]['utc']<b and (j==len(P) or P[j]['utc']>a):
   assert i>0 and j<len(P),'Need complete boundary context'
   start,end,last=P[i],P[j],P[j-1];rows=P[i:j];n=start['navigation'];im=imu(start)
   causes=set()
   for x in rows:
    g=raw(x)
    if g['carrier']!='fixed':causes.add('carrier '+g['carrier'])
    if not g['headValid'] or not g['relpos_valid']:causes.add('invalid flags')
    if not .8<=g['relpos_length_m']<=1.3:causes.add('baseline outside range')
    if g['relpos_heading_accuracy_deg']>1:causes.add('accuracy >1 deg')
    if x['pose']['quality']['heading_age_s']>1:causes.add('heading stale')
   record=dict(interval=name,event=len(result)+1,loss=clock(start['utc']),recovery=clock(end['utc']),duration_s=end['monotonic_s']-start['monotonic_s'],last_trusted_gnss_deg=P[i-1]['navigation']['heading_deg'],imu_prediction_at_loss_deg=start['pose']['heading_deg'],seconds_since_gnss_correction=start['pose']['heading_anchor_age_s'],imu_update_age_ms=(start['monotonic_s']-im['monotonic_s'])*1000,imu_before_recovery_deg=last['pose']['heading_deg'],gnss_at_recovery_deg=end['navigation']['heading_deg'],recovery_delta_signed_deg=diff(last['pose']['heading_deg'],end['navigation']['heading_deg']),recovery_delta_abs_deg=abs(diff(last['pose']['heading_deg'],end['navigation']['heading_deg'])),comparison_separation_ms=(end['monotonic_s']-last['monotonic_s'])*1000,assisted_elapsed_at_loss=n['assisted_elapsed_s'],position_fixed_fraction=sum(x['pose']['quality']['position_healthy'] for x in rows)/len(rows),supported_fraction=sum(x['navigation']['supported'] for x in rows)/len(rows),causes=sorted(causes))
   result.append(record)
  i=j
 all_events.extend(result)
seconds=[]
# Inspect first recorded pose at/after each exact wall-clock second.
for sec in range(28,37):
 stamp='2026-11-28T18:29:%02d'%sec
 x=next(x for x in P if x['utc']>=stamp);g=raw(x);im=imu(x)
 seconds.append(dict(time=clock(x['utc']),gnss_deg=g['heading_deg'],prediction_deg=x['pose']['heading_deg'],signed_gap_deg=diff(x['pose']['heading_deg'],g['heading_deg']),anchor_age_s=x['pose']['heading_anchor_age_s'],heading_age_s=x['pose']['quality']['heading_age_s'],heading_healthy=x['pose']['quality']['heading_healthy'],position_fixed=x['pose']['quality']['position_healthy'],gyro_z_dps=im['gyro_z_corrected_dps'],reported_accuracy_deg=g['relpos_heading_accuracy_deg'],baseline_m=g['relpos_length_m']))
# Native-heading changes and 20 Hz predictions in the critical second.
critical=[]
for x in P:
 if '2026-11-28T18:29:33.5'<=x['utc']<='2026-11-28T18:29:34.8':
  g=raw(x);critical.append(dict(time=clock(x['utc']),prediction_deg=x['pose']['heading_deg'],gnss_deg=g['heading_deg'],heading_timestamp=g['relposned_timestamp'],heading_healthy=x['pose']['quality']['heading_healthy'],position_fixed=x['pose']['quality']['position_healthy'],anchor_age_s=x['pose']['heading_anchor_age_s'],accuracy_deg=g['relpos_heading_accuracy_deg'],baseline_m=g['relpos_length_m']))
anchors=[x for x in E if x['payload'].get('event')=='shadow_heading_anchor' and '2026-11-28T18:29:20'<=x['utc']<='2026-11-28T18:29:37']
OUT.mkdir(parents=True,exist_ok=True)
for filename,data in [('heading_events_transition1_square1_20261129',all_events),('event3_second_by_second_20261129',seconds),('event3_high_resolution_20261129',critical),('event3_gnss_anchors_20261129',anchors)]:
 (OUT/(filename+'.json')).write_text(json.dumps(data,indent=2)+'\n')
 if data and filename!='event3_gnss_anchors_20261129':
  with (OUT/(filename+'.csv')).open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=data[0].keys());w.writeheader();w.writerows(data)
print('EVENTS',json.dumps(all_events,indent=2));print('SECONDS',json.dumps(seconds,indent=2));print('ANCHORS',json.dumps(anchors,indent=2))
