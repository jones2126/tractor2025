"""2026-11-29: prepare offline rotation comparison inputs; never change control.

Nominal geometry comes from historical controller assumptions, not commissioning.
The JSON intermediate is authored into CSV through the bundled spreadsheet tool.
"""
from pathlib import Path
import bisect
import csv
import datetime as dt
import json
import math

OUT = Path('field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261128_manual_sensor_replay')
WORK = Path('outputs/rotation_review_20261129')
SOURCE = OUT / 'transition1_rotation_exploration_132925_133007_20261129.csv'
WHEELBASE = 1.27
TRACK = 29 * .0254
MAX_STEER = .623


def typed(x):
    if x == '':
        return None
    if x in ('True', 'False'):
        return x == 'True'
    try:
        return float(x)
    except ValueError:
        return x


def wrap(a):
    return (a + 180) % 360 - 180


with SOURCE.open(encoding='utf-8-sig') as handle:
    original = list(csv.DictReader(handle))
rows = [{k: typed(v) for k, v in row.items()} for row in original]
times = [r['source_monotonic_s'] for r in rows]
steering_integral = 0.
integral = []
valid_integral = []
prior_rate = None
previous = None
for r in rows:
    angle_normalized = (r['steer_feedback_pot'] - 525) / (360 if r['steer_feedback_pot'] >= 525 else 334)
    effective_angle = angle_normalized * MAX_STEER
    v = r['wheel_speed_mean_reviewed_mps']
    good = (v is not None and r['status_receipt_age_s'] <= .25
            and r['steer_telemetry_age_s'] <= .25
            and 191 <= r['steer_feedback_pot'] <= 885)
    rate = -v / WHEELBASE * math.tan(effective_angle) * 180 / math.pi if good else None
    if previous is not None and rate is not None and prior_rate is not None:
        steering_integral += .5 * (rate + prior_rate) * (r['source_monotonic_s'] - previous['source_monotonic_s'])
    integral.append(steering_integral)
    valid_integral.append(good)
    r['_nominal_steer_angle_left_deg'] = math.degrees(effective_angle)
    r['_nominal_steering_yaw_rate_cw_dps'] = rate
    previous = r
    prior_rate = rate

output = []
for i, row in enumerate(rows):
    # Use the latest existing row at or before one second ago; never look ahead.
    j = bisect.bisect_right(times, times[i] - 1.) - 1
    correction_age = row['prediction_seconds_since_gnss_correction']
    stamp = dt.datetime.fromisoformat(row['time_eastern'])
    extra = dict(
        imu_heading_correction_age_s=correction_age,
        imu_last_gnss_correction_eastern=(stamp-dt.timedelta(seconds=correction_age)).isoformat(timespec='milliseconds'),
        comparison_window_s=None,
        gnss_rotation_raw_window_cw_deg=None,
        gnss_rotation_healthy_window_cw_deg=None,
        gnss_heading_healthy_entire_window=None,
        gnss_heading_decode_span_s=None,
        imu_rotation_window_cw_deg=None,
        wheel_rotation_nominal_window_cw_deg=None,
        steering_rotation_nominal_window_cw_deg=None,
        wheel_minus_imu_window_deg=None,
        steering_minus_imu_window_deg=None,
        imu_minus_healthy_gnss_window_deg=None,
        wheel_minus_healthy_gnss_window_deg=None,
        steering_minus_healthy_gnss_window_deg=None,
        nominal_effective_steer_angle_left_deg=row['_nominal_steer_angle_left_deg'],
        nominal_steering_yaw_rate_cw_dps=row['_nominal_steering_yaw_rate_cw_dps'],
        model_wheelbase_assumed_m=WHEELBASE,
        model_rear_track_assumed_m=TRACK,
        model_max_steer_assumed_rad=MAX_STEER,
        model_geometry_status='HISTORICAL_ASSUMPTIONS_NOT_CALIBRATED',
        wheel_model_assumes_rear_encoders=True,
    )
    if j >= 0:
        old = rows[j]
        subset = rows[j:i+1]
        elapsed = times[i] - times[j]
        # One recorded pose interval is about 0.10 s; retain the actual span.
        assert 1. <= elapsed < 1.11
        heading_good = all(r['heading_confirmed'] for r in subset)
        raw_delta = wrap(row['gnss_heading_deg'] - old['gnss_heading_deg'])
        gyro_delta = row['imu_rotation_cw_since_start_deg'] - old['imu_rotation_cw_since_start_deg']
        imu_good = all(r['imu_fresh'] and r['imu_calibrated'] for r in subset) and len({r['imu_yaw_segment'] for r in subset}) == 1
        wheel_good = all(r[f'encoder_{s}_contiguous'] and r[f'encoder_{s}_sample_age_s'] <= .5 for r in subset for s in ('l','r'))
        wheel_delta = math.degrees((row['left_minus_right_distance_reviewed_m']-old['left_minus_right_distance_reviewed_m']) / TRACK) if wheel_good else None
        steer_delta = integral[i] - integral[j] if all(valid_integral[j:i+1]) else None
        gnss_delta = raw_delta if heading_good else None
        extra.update(comparison_window_s=elapsed,
                     gnss_rotation_raw_window_cw_deg=raw_delta,
                     gnss_rotation_healthy_window_cw_deg=gnss_delta,
                     gnss_heading_healthy_entire_window=heading_good,
                     gnss_heading_decode_span_s=(dt.datetime.fromisoformat(row['gnss_heading_decode_utc'])-dt.datetime.fromisoformat(old['gnss_heading_decode_utc'])).total_seconds(),
                     imu_rotation_window_cw_deg=gyro_delta if imu_good else None,
                     wheel_rotation_nominal_window_cw_deg=wheel_delta,
                     steering_rotation_nominal_window_cw_deg=steer_delta,
                     wheel_minus_imu_window_deg=wheel_delta-gyro_delta if wheel_delta is not None and imu_good else None,
                     steering_minus_imu_window_deg=steer_delta-gyro_delta if steer_delta is not None and imu_good else None,
                     imu_minus_healthy_gnss_window_deg=gyro_delta-gnss_delta if gnss_delta is not None and imu_good else None,
                     wheel_minus_healthy_gnss_window_deg=wheel_delta-gnss_delta if gnss_delta is not None and wheel_delta is not None else None,
                     steering_minus_healthy_gnss_window_deg=steer_delta-gnss_delta if gnss_delta is not None and steer_delta is not None else None)
    # Put requested comparisons first, retaining every original column unchanged.
    clean = {k:v for k,v in row.items() if not k.startswith('_')}
    output.append(dict(time_eastern=clean['time_eastern'], **extra, **{k:v for k,v in clean.items() if k!='time_eastern'}))

compact_keys = ['time_eastern','imu_heading_correction_age_s','imu_last_gnss_correction_eastern',
                'comparison_window_s','gnss_heading_healthy_entire_window',
                'gnss_rotation_healthy_window_cw_deg','imu_rotation_window_cw_deg',
                'wheel_rotation_nominal_window_cw_deg','steering_rotation_nominal_window_cw_deg',
                'wheel_minus_imu_window_deg','steering_minus_imu_window_deg',
                'heading_event','gnss_heading_deg','imu_prediction_deg','gnss_speed_mps',
                'wheel_speed_mean_reviewed_mps','steer_setpoint_pot','steer_feedback_pot',
                'steer_pwm','nominal_effective_steer_angle_left_deg',
                'model_wheelbase_assumed_m','model_rear_track_assumed_m','model_geometry_status']
compact=[]
bucket=-1
for row in output:
    current=int(row['elapsed_s'])
    if current != bucket and row['comparison_window_s'] is not None:
        compact.append({k:row[k] for k in compact_keys})
        bucket=current
WORK.mkdir(parents=True,exist_ok=True)
def matrix(records):
    keys=list(records[0])
    return [keys]+[[r[k] for k in keys] for r in records]
(WORK/'comparison_input.json').write_text(json.dumps(dict(full=matrix(output),compact=matrix(compact)),allow_nan=False),encoding='utf-8')
assert len(output)==839
assert all(r['imu_heading_correction_age_s'] == r['prediction_seconds_since_gnss_correction'] for r in output)
for source,result in zip(rows,output):
    assert all(result[k]==v for k,v in source.items() if not k.startswith('_'))
print(json.dumps(dict(rows=len(output),columns=len(output[0]),compact_rows=len(compact),assumed_track_m=TRACK),indent=2))
