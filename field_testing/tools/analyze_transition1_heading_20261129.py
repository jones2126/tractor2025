from pathlib import Path
import json,datetime as dt,bisect,statistics
root=Path('field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28')
P=[];G=[]
for channel,target in [('pose',P),('gnss',G)]:
 for p in sorted(root.glob('telemetry_*/'+channel+'.jsonl')):
  for line in p.open():
   x=json.loads(line)
   if '2026-11-28T18:28:30'<=x['utc']<='2026-11-28T18:30:20':target.append(x['payload'] if channel=='pose' else x)
gt=[x['monotonic_s'] for x in G]
def raw(p):
 i=bisect.bisect_left(gt,p['monotonic_s']);opts=G[max(0,i-1):i+1];x=min(opts,key=lambda x:abs(x['monotonic_s']-p['monotonic_s']));return x['payload']
def tm(x):return dt.datetime.fromisoformat(x).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
a='2026-11-28T18:29:21';b='2026-11-28T18:30:07'
events=[];i=0
while i<len(P):
 if P[i]['pose']['quality']['heading_healthy']:i+=1;continue
 j=i+1
 while j<len(P) and not P[j]['pose']['quality']['heading_healthy']:j+=1
 if P[i]['utc']<b and (j==len(P) or P[j]['utc']>a):
  start=P[i];last=P[j-1];recovery=P[j] if j<len(P) else None;rows=P[i:j];g=raw(start)
  causes=[]
  for x in rows:
   z=raw(x);bad=[]
   if z['carrier']!='fixed':bad.append('carrier='+z['carrier'])
   for key in ('headValid','relpos_valid','relpos_gnss_fix_ok','relpos_diff_solution','relpos_moving'):
    if z.get(key) is not True:bad.append(key+'='+str(z.get(key)))
   if not .8<=z['relpos_length_m']<=1.3:bad.append('baseline outside range')
   if z['relpos_heading_accuracy_deg']>1:bad.append('accuracy >1 deg')
   if x['pose']['quality']['heading_age_s']>1:bad.append('heading stale')
   for v in bad:
    if v not in causes:causes.append(v)
  n=start['navigation'];rec=raw(recovery) if recovery else None
  events.append(dict(start=tm(start['utc']),recovery=tm(recovery['utc']) if recovery else None,duration_s=recovery['monotonic_s']-start['monotonic_s'] if recovery else None,causes=causes,last_healthy_gnss_deg=raw(P[i-1])['heading_deg'] if i else None,prediction_at_loss_deg=start['pose']['heading_deg'],last_anchor_age_at_loss_s=start['pose']['heading_anchor_age_s'],prediction_before_recovery_deg=last['pose']['heading_deg'],last_degraded_raw_heading_deg=raw(last)['heading_deg'],recovered_gnss_deg=rec['heading_deg'] if rec else None,recovery_disagreement_deg=abs((last['pose']['heading_deg']-rec['heading_deg']+180)%360-180) if rec else None,assistance_elapsed_at_loss_s=n['assisted_elapsed_s'],supported_at_loss=n['supported'],supported_fraction=sum(x['navigation']['supported'] for x in rows)/len(rows),position_fixed_fraction=sum(x['pose']['quality']['position_healthy'] for x in rows)/len(rows),imu_fresh_all=all(x['pose']['quality']['imu_fresh'] for x in rows),imu_calibrated_all=all(x['pose']['quality']['imu_calibrated'] for x in rows),published_heading_equals_prediction=all(abs(x['navigation']['heading_deg']-x['pose']['heading_deg'])<1e-8 for x in rows),details=[dict(time=tm(x['utc']),prediction=x['pose']['heading_deg'],navigation=x['navigation'],raw_gnss=raw(x)) for x in rows]))
 i=j
out=Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay');(out/'transition1_heading_events_20261129.json').write_text(json.dumps(events,indent=2)+'\n')
print(json.dumps([{k:v for k,v in e.items() if k!='details'} for e in events],indent=2))
