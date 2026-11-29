"""November 29, 2026: operator-selected interval heading review; offline only."""
from pathlib import Path
import json,datetime as dt,statistics,math
root=Path('field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28')
intervals=[('Transition 1','13:29:21','13:30:07'),('Square 1','13:30:15','13:32:44'),('Square 2','13:34:25','13:36:23'),('Transition 2','13:36:47','13:37:42')]
imu=[];poses=[]
for p in sorted(root.glob('telemetry_*/imu.jsonl')):
 for line in p.open():
  r=json.loads(line)['payload'];r['_epoch']=dt.datetime.fromisoformat(r['utc']).timestamp();imu.append(r)
for p in sorted(root.glob('telemetry_*/pose.jsonl')):
 for line in p.open():
  r=json.loads(line)['payload'];r['_epoch']=dt.datetime.fromisoformat(r['utc']).timestamp();poses.append(r)
def circ(a,b):return (a-b+180)%360-180
def stats(v):
 v=sorted(v)
 return {'median':statistics.median(v),'p95':v[int((len(v)-1)*.95)],'maximum':max(v)} if v else None
replay=json.loads((Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay')/'heading_replay_report.json').read_text())
results=[]
for name,start,end in intervals:
 a=dt.datetime.fromisoformat('2026-11-28T'+start+'-05:00').timestamp();b=dt.datetime.fromisoformat('2026-11-28T'+end+'-05:00').timestamp()
 rows=[r for r in imu if a<=r['_epoch']<=b];pr=[r for r in poses if a<=r['_epoch']<=b]
 unique=[];stamp=None
 for r in rows:
  if r.get('gnss_relposned_timestamp')!=stamp:unique.append(r);stamp=r.get('gnss_relposned_timestamp')
 good=[r for r in unique if r.get('gnss_heading_usable')]
 unwrapped=sum(circ(y['gnss_heading_deg'],x['gnss_heading_deg']) for x,y in zip(unique,unique[1:]))
 pred=[abs(circ(r['pose']['heading_deg'],r['navigation']['heading_deg'])) for r in pr if r.get('navigation',{}).get('heading_confirmed') and r.get('pose',{}).get('heading_deg') is not None]
 result={'name':name,'start_eastern':start,'end_eastern':end,'duration_s':b-a,'imu_rows':len(rows),'native_heading_updates':len(unique),'combined_position_and_heading_usable_fraction':len(good)/len(unique),'rtk_fixed_fraction':sum(r['gnss_fix_quality']=='RTK Fixed' for r in rows)/len(rows),'gnss_start_deg':unique[0]['gnss_heading_deg'],'gnss_end_deg':unique[-1]['gnss_heading_deg'],'gnss_net_turn_clockwise_deg':unwrapped,'imu_net_turn_clockwise_deg':-(rows[-1]['relative_yaw_ccw_deg']-rows[0]['relative_yaw_ccw_deg']),'imu_once_anchor_error_deg':stats([abs(circ(r['imu_compass_once_anchored_deg'],r['gnss_heading_deg'])) for r in good]),'five_second_anchor_prediction_error_deg':stats(pred),'gyro_peak_dps':{axis:max(abs(r['gyro_'+axis+'_corrected_dps']) for r in rows) for axis in 'xyz'},'timing_gaps':sum(r.get('timing_gap',0) for r in rows),'yaw_segments':sorted(set(r['yaw_segment'] for r in rows))}
 offset=rows[0]['_epoch']-rows[0]['monotonic_s']
 complete=[w for w in replay['windows'] if a<=w['start_monotonic_s']+offset and w['start_monotonic_s']+offset+10<=b]
 result['offline_10s_windows']=len(complete)
 result['offline_10s_worst_deg']=max((w['max_abs_error_deg'] for w in complete),default=None)
 results.append(result)
print(json.dumps(results,indent=2))
out=Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay')
(out/'operator_intervals_heading_20261129.json').write_text(json.dumps(results,indent=2)+'\n')
