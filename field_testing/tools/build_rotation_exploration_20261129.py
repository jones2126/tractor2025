"""2026-11-29: causal telemetry join for Transition 1 steering/heading exploration.
No control changes. Source-monotonic sensor times plus recorder availability gates.
"""
from pathlib import Path
import json,csv,bisect,datetime as dt,math,hashlib,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tractor_rpi.tools.export_telemetry_run import verify
ROOT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/runs/20261128_manual/2026-11-28')
OUT=Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay')
SCALES={'L':11324.463159335863,'R':11303.42226070444}
def load(channel):
 result=[]
 for p in sorted(ROOT.glob('telemetry_*/'+channel+'.jsonl')):
  for line in p.open():
   r=json.loads(line)
   if '2026-11-28T18:29:20'<=r['utc']<='2026-11-28T18:30:08':result.append(r)
 return result
manifests={p.name:verify(p) for p in sorted(ROOT.glob('telemetry_*'))}
channels={c:load(c) for c in ['pose','gnss','imu','encoders','status']}
# Every join must have arrived by the pose's recorder time and have no future sensor time.
def source_time(x):return x['payload'].get('monotonic_s',x['monotonic_s'])
def available(records,pose):
 t=pose['payload']['monotonic_s'];arrival=pose['monotonic_s']
 candidates=[x for x in records if x['monotonic_s']<=arrival and source_time(x)<=t]
 return max(candidates,key=source_time) if candidates else None
def angle(a,b):return (a-b+180)%360-180
def clock(s):return dt.datetime.fromisoformat(s).astimezone(dt.timezone(dt.timedelta(hours=-5))).isoformat(timespec='milliseconds')
events=json.loads((OUT/'heading_events_transition1_square1_20261129.json').read_text())
events=[e for e in events if e['interval']=='Transition 1']
wheel={s:sorted([x for x in channels['encoders'] if x['payload']['side']==s],key=source_time) for s in SCALES}
for s,records in wheel.items():
 prev=None
 for x in records:
  p=x['payload'];delta=None if prev is None else (p['device_ms']-prev)&0xffffffff
  x['_device_interval_s']=None if delta is None else delta/1000
  prev=p['device_ms']
rows=[];previous=None;cum_ticks={s:0 for s in SCALES};counted={s:set() for s in SCALES};zero_yaw=None
for outer in channels['pose']:
 p=outer['payload']
 if not '2026-11-28T18:29:25'<=p['utc']<='2026-11-28T18:30:07':continue
 t=p['monotonic_s'];nav=p['navigation'];shadow=p['pose'];q=shadow['quality'];g=available(channels['gnss'],outer);im=available(channels['imu'],outer);st=available(channels['status'],outer)
 assert g and im and st
 gp,ip,sp=g['payload'],im['payload'],st['payload'];steer=sp.get('steering',{});arb=sp.get('rpi_arbitrator',{});tr=sp.get('transmission',{})
 if zero_yaw is None:zero_yaw=ip['relative_yaw_ccw_deg']
 local=clock(p['utc']);tod=local[11:23]
 event=next((e for e in events if e['loss']<=tod<e['recovery']),None)
 row=dict(time_eastern=local,time_utc=p['utc'],elapsed_s=t-(rows[0]['source_monotonic_s'] if rows else t),source_monotonic_s=t,pose_sequence=p['sequence'],heading_event=event['event'] if event else '',event_loss=event['loss'] if event else '',event_recovery=event['recovery'] if event else '',event_duration_s=event['duration_s'] if event else '',event_last_trusted_gnss_deg=event['last_trusted_gnss_deg'] if event else '',event_prediction_at_loss_deg=event['imu_prediction_at_loss_deg'] if event else '',event_seconds_since_correction_at_loss=event['seconds_since_gnss_correction'] if event else '',event_prediction_before_recovery_deg=event['imu_before_recovery_deg'] if event else '',event_recovered_gnss_deg=event['gnss_at_recovery_deg'] if event else '',event_recovery_delta_abs_deg=event['recovery_delta_abs_deg'] if event else '',gnss_heading_deg=gp['heading_deg'],imu_prediction_deg=shadow['heading_deg'],prediction_minus_gnss_deg=angle(shadow['heading_deg'],gp['heading_deg']),prediction_seconds_since_gnss_correction=shadow['heading_anchor_age_s'],navigation_heading_deg=nav['heading_deg'],navigation_heading_assisted=nav['heading_assisted'],navigation_supported=nav['supported'],assisted_elapsed_s=nav['assisted_elapsed_s'],position_confirmed=q['position_healthy'],heading_confirmed=q['heading_healthy'],gnss_fix=gp['fix_quality'],gnss_carrier=gp['carrier'],gnss_head_valid=gp['headValid'],gnss_relpos_valid=gp['relpos_valid'],gnss_heading_accuracy_deg=gp['relpos_heading_accuracy_deg'],gnss_baseline_m=gp['relpos_length_m'],gnss_heading_decode_utc=gp['relposned_timestamp'],gnss_heading_age_s=q['heading_age_s'],gnss_position_age_s=q['position_age_s'],gnss_speed_mps=gp['speed_mps'],gnss_speed_decode_utc=gp['speed_timestamp'],gnss_lat=gp['lat'],gnss_lon=gp['lon'],imu_sample_age_ms=(t-ip['monotonic_s'])*1000,imu_fresh=q['imu_fresh'],imu_calibrated=q['imu_calibrated'],imu_gyro_x_dps=ip['gyro_x_corrected_dps'],imu_gyro_y_dps=ip['gyro_y_corrected_dps'],imu_gyro_z_ccw_dps=ip['gyro_z_corrected_dps'],imu_yaw_rate_cw_dps=-ip['gyro_z_corrected_dps'],imu_rotation_cw_since_start_deg=-(ip['relative_yaw_ccw_deg']-zero_yaw),imu_yaw_segment=ip['yaw_segment'],imu_accel_x_g=ip['accel_x_g'],imu_accel_y_g=ip['accel_y_g'],imu_accel_z_g=ip['accel_z_g'],status_receipt_age_s=outer['monotonic_s']-st['monotonic_s'],bridge_actual_output=arb.get('actual_serial_output'),bridge_drive_percent=arb.get('joined_drive'),bridge_steer_normalized=arb.get('joined_steering'),teensy_steer_normalized=steer.get('normalized_command'),steer_setpoint_pot=steer.get('setpoint'),steer_feedback_pot=steer.get('current'),steer_error_pot=steer.get('error'),steer_direction=steer.get('direction'),steer_pwm=steer.get('pwm'),steer_left_pwm=steer.get('left_pwm'),steer_right_pwm=steer.get('right_pwm'),steer_pid_output=steer.get('pid_output'),steer_pid_active=steer.get('pid_active'),steer_deadband_active=steer.get('deadband_active'),steer_cmd_age_ms=steer.get('cmd_age_ms'),steer_telemetry_age_s=steer.get('age'),steer_teensy_device_ms=steer.get('teensy_timestamp_ms'),steer_sequence=steer.get('sequence'),transmission_requested_target=tr.get('target'),transmission_actual_target=tr.get('actual_target'),transmission_feedback=tr.get('current'))
 for s in SCALES:
  x=available(wheel[s],outer);assert x
  z=x['payload'];age=t-z['monotonic_s'];valid=age<=.5 and z['contiguous'];interval=x['_device_interval_s']
  new_ticks=0;new_records=0
  for y in wheel[s]:
   key=(y['payload']['device_ms'],y['source']['session'])
   if key not in counted[s] and source_time(y)<=t and y['monotonic_s']<=outer['monotonic_s']:
    counted[s].add(key)
    if previous is not None and y['payload']['contiguous']:
     new_ticks+=y['payload']['delta_ticks'];new_records+=1
  cum_ticks[s]+=new_ticks
  pre='encoder_'+s.lower()+'_'
  row.update({pre+'device_ms':z['device_ms'],pre+'sample_age_s':age,pre+'contiguous':z['contiguous'],pre+'raw_delta_ticks_repeated':z['delta_ticks'],pre+'reported_speed_mps':z['reported_speed_mps'],pre+'reported_delta_m_repeated':z['reported_delta_m'],pre+'reviewed_ticks_per_m':SCALES[s],pre+'offline_speed_from_reviewed_scale_mps':z['delta_ticks']/SCALES[s]/interval if valid and interval and 0<interval<=.5 else None,pre+'new_ticks_in_receipt_interval':new_ticks,pre+'new_records_in_receipt_interval':new_records,pre+'cumulative_ticks_since_start':cum_ticks[s],pre+'cumulative_distance_reviewed_m':cum_ticks[s]/SCALES[s],pre+'runtime_scale_calibrated':z['scale_calibrated']})
 row['wheel_speed_mean_reviewed_mps']=(row['encoder_l_offline_speed_from_reviewed_scale_mps']+row['encoder_r_offline_speed_from_reviewed_scale_mps'])/2 if row['encoder_l_offline_speed_from_reviewed_scale_mps'] is not None and row['encoder_r_offline_speed_from_reviewed_scale_mps'] is not None else None
 row['left_minus_right_distance_reviewed_m']=row['encoder_l_cumulative_distance_reviewed_m']-row['encoder_r_cumulative_distance_reviewed_m']
 if previous:
  step=t-previous['source_monotonic_s'];row['imu_increment_cw_deg']=row['imu_rotation_cw_since_start_deg']-previous['imu_rotation_cw_since_start_deg'];row['steer_feedback_rate_counts_s']=(row['steer_feedback_pot']-previous['steer_feedback_pot'])/step
 else:row['imu_increment_cw_deg']=0;row['steer_feedback_rate_counts_s']=None
 row['_receipt']=outer['monotonic_s'];rows.append(row);previous=row
for r in rows:r.pop('_receipt')
assert all(r['imu_sample_age_ms']>=0 and r['status_receipt_age_s']>=0 for r in rows)
filename='transition1_rotation_exploration_132925_133007_20261129.csv'
with (OUT/filename).open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
(OUT/'transition1_rotation_exploration_provenance_20261129.json').write_text(json.dumps(dict(start='2026-11-28T13:29:25-05:00',end='2026-11-28T13:30:07-05:00',rows=len(rows),columns=len(rows[0]),verified_manifests=manifests,builder_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),scales=SCALES),indent=2)+'\n')
print(json.dumps(dict(csv=str(OUT/filename),rows=len(rows),columns=len(rows[0]),first=rows[0]['time_eastern'],last=rows[-1]['time_eastern']),indent=2))
