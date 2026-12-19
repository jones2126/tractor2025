# Production placement reviewed 2026-11-20; Phase 1 runtime updated 2026-11-25.
"""Position-service calculations; assisted position added 2026-12-01.

Internal module of calc_publish_position.py, not another process. The opt-in
same-boot navigation statement supplies Pure Pursuit and the bridge with the
best supported pose. Phase 2 integrates signed, reviewed wheel distances with
source-time gyro-aligned heading from the last Fixed position. The shared
5-second allowance covers gyro-only heading and encoder-assisted position.
The opt-in position-bearing handoff retains the 0.5 m/s assisted speed cap.
The bridge alone grants motion; sensor continuity/freshness can stop assistance
earlier. Both confirmed sources for 5 s reset the incident, not brief recovery.
Raw GNSS UDP copies and historical shadow snapshots remain distinct. Wheel
heading/EKF are not used for control. Field validation remains pending.
"""
from __future__ import annotations

import math
import statistics
import json
import time
from pathlib import Path
from collections import deque

# Phase 1 contract added 2026-11-25. Raw GNSS UDP schemas remain unchanged.
NAVIGATION_PATH = Path('/run/tractor-position/navigation.json')
HEADING_MASK_PATH = Path('/run/tractor-position/heading-mask.json')
ASSISTED_SPEED_MPS = 0.5
ASSISTED_LIMIT_S = 5.0  # Al's revised field policy, 2026-11-30.
POSITION_HEADING_WINDOW_S = .4
POSITION_HEADING_WINDOW_TOLERANCE_S = .15
POSITION_HEADING_MAX_AGE_S = .4
POSITION_HEADING_MIN_DISTANCE_M = .10
POSITION_HEADING_MIN_FORWARD_MPS = .10


class HeadingEKFObservation:
    """2026-11-29 candidate: heading/rate/gyro-bias EKF, NEVER control authority.

    Degrees, clockwise-positive. Geometry-derived rate observations are optional.
    Their correlated errors are combined before a single rate update. Noise and
    geometry remain experimental; the published Phase 1 contract is untouched.
    """

    CONFIG = dict(gnss_sigma_deg=1.0, gyro_sigma_dps=.5,
                  acceleration_noise_dps_sqrt_s=10., bias_walk_dps_sqrt_s=.03,
                  wheel_sigma_dps=5., steering_sigma_dps=8., model_correlation=.5)

    def __init__(self, config=None):
        self.config = dict(self.CONFIG, **(config or {}))
        if any(not finite(v) or v <= 0 for k, v in self.config.items()
               if k != 'model_correlation'):
            raise ValueError('EKF noise settings must be positive and finite')
        if not finite(self.config['model_correlation']) or not 0 <= self.config['model_correlation'] < 1:
            raise ValueError('Invalid model correlation')
        self.x = None
        self.p = None
        self.last = None
        self.last_gnss = None
        self.counts = dict(gnss=0, gyro=0, models=0, rejected=0, gaps=0)

    @staticmethod
    def multiply(a, b):
        return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

    @staticmethod
    def transpose(a):
        return [list(row) for row in zip(*a)]

    def advance(self, now):
        if not finite(now):
            raise ValueError('Invalid EKF time')
        if self.last is None:
            self.last = now
            return
        delta = now-self.last
        if delta < 0:
            raise ValueError('EKF input went backwards')
        self.last = now
        if self.x is None:
            return
        if delta > .05:
            self.x = self.p = None
            self.counts['gaps'] += 1
            return
        self.x[0] = (self.x[0]+self.x[1]*delta) % 360
        f = [[1., delta, 0.], [0., 1., 0.], [0., 0., 1.]]
        self.p = self.multiply(self.multiply(f, self.p), self.transpose(f))
        q = self.config['acceleration_noise_dps_sqrt_s']**2
        self.p[0][0] += q*delta**3/3
        self.p[0][1] += q*delta**2/2
        self.p[1][0] += q*delta**2/2
        self.p[1][1] += q*delta
        self.p[2][2] += self.config['bias_walk_dps_sqrt_s']**2*delta

    def correct(self, value, h, variance, circular=False):
        if self.x is None or not finite(value) or not finite(variance) or variance <= 0:
            return False
        residual = value-sum(v*w for v, w in zip(h, self.x))
        if circular:
            residual = (residual+180) % 360-180
        ph = [sum(self.p[i][j]*h[j] for j in range(3)) for i in range(3)]
        innovation_var = variance+sum(h[i]*ph[i] for i in range(3))
        if not finite(innovation_var) or innovation_var <= 0:
            raise ValueError('Invalid EKF covariance')
        if circular and abs(residual) > max(15., 5*math.sqrt(innovation_var)):
            self.counts['rejected'] += 1
            return False
        gain = [v/innovation_var for v in ph]
        self.x = [v+k*residual for v, k in zip(self.x, gain)]
        self.x[0] %= 360
        # Joseph covariance update retains positive covariance under roundoff.
        a = [[float(i == j)-gain[i]*h[j] for j in range(3)] for i in range(3)]
        p = self.multiply(self.multiply(a, self.p), self.transpose(a))
        self.p = [[p[i][j]+gain[i]*variance*gain[j] for j in range(3)] for i in range(3)]
        return True

    def observe_heading(self, now, heading, accuracy_deg=1.):
        self.advance(now)
        if not finite(heading) or not 0 <= heading < 360 or not finite(accuracy_deg) or accuracy_deg < 0:
            return False
        variance = max(self.config['gnss_sigma_deg'], accuracy_deg)**2
        if self.x is None:
            self.x = [heading, 0., 0.]
            self.p = [[variance, 0., 0.], [0., 25., 0.], [0., 0., 1.]]
            accepted = True
        else:
            accepted = self.correct(heading, [1., 0., 0.], variance, circular=True)
        if accepted:
            self.last_gnss = now
            self.counts['gnss'] += 1
        return accepted

    def observe_gyro(self, now, clockwise_rate):
        self.advance(now)
        if self.correct(clockwise_rate, [0., 1., 1.], self.config['gyro_sigma_dps']**2):
            self.counts['gyro'] += 1

    def observe_models(self, now, wheel_rate=None, steering_rate=None):
        self.advance(now)
        c = self.config
        if finite(wheel_rate) and finite(steering_rate):
            rw, rs = c['wheel_sigma_dps']**2, c['steering_sigma_dps']**2
            covariance = c['model_correlation']*math.sqrt(rw*rs)
            denom = rw+rs-2*covariance
            rate = ((rs-covariance)*wheel_rate+(rw-covariance)*steering_rate)/denom
            variance = (rw*rs-covariance**2)/denom
        elif finite(wheel_rate):
            rate, variance = wheel_rate, c['wheel_sigma_dps']**2
        elif finite(steering_rate):
            rate, variance = steering_rate, c['steering_sigma_dps']**2
        else:
            return
        if self.correct(rate, [0., 1., 0.], variance):
            self.counts['models'] += 1

    def snapshot(self, now):
        # Read-only: do not advance/filter on a 20 Hz publication request.
        fresh = self.last is not None and 0 <= now-self.last <= .1
        return dict(status='EKF_OBSERVATION_DRAFT_UNTESTED', valid_for_control=False,
                    available=bool(self.x is not None and fresh),
                    heading_deg=None if self.x is None else self.x[0],
                    yaw_rate_cw_dps=None if self.x is None else self.x[1],
                    residual_gyro_bias_cw_dps=None if self.x is None else self.x[2],
                    heading_sigma_deg=None if self.p is None else math.sqrt(max(0., self.p[0][0])),
                    gnss_correction_age_s=None if self.last_gnss is None else now-self.last_gnss,
                    counts=dict(self.counts), config=dict(self.config))


class HeadingObservationCandidates:
    """2026-11-29 opt-in recorder comparison inside the existing producer.

    Two EKFs and a latest-GNSS-anchor predictor, none read by navigation().
    Uses existing sensor events and existing readiness status queries only.
    """

    def __init__(self):
        self.filters = [HeadingEKFObservation(), HeadingEKFObservation()]
        self.wheels = {s: deque(maxlen=12) for s in 'LR'}
        self.device_ms = dict.fromkeys('LR')
        self.status = None
        self.count = None
        self.last_models = None
        self.last_rates = (None, None)
        self.latest_anchor = self.latest_yaw = self.latest_anchor_time = None
        self.segment = None

    def model_rates(self, now):
        speeds = {}
        scales = {'L':11324.463159335863, 'R':11303.42226070444}
        for side, records in self.wheels.items():
            distance = coverage = 0.
            for end, interval, ticks in records:
                overlap = max(0., min(now,end)-max(now-.5,end-interval))
                distance += ticks/scales[side]*overlap/interval
                coverage += overlap
            if not records or not 0 <= now-records[-1][0] <= .25 or coverage < .4:
                return None, None
            speeds[side] = distance/coverage
        wheel_rate = math.degrees((speeds['L']-speeds['R'])/.7366)
        steering_rate = None
        if self.status and 0 <= now-self.status['received_mono'] <= .25:
            steer = self.status['payload'].get('steering',{})
            pot = steer.get('current')
            if finite(pot) and 191 <= pot <= 885 and 0 <= steer.get('age',99) <= .25:
                normalized = (pot-525)/(360 if pot>=525 else 334)
                steering_rate = -math.degrees(sum(speeds.values())/2/1.27*math.tan(normalized*.623))
        return wheel_rate, steering_rate

    def ingest(self, item, model):
        source, now = item['source'], item['mono']
        if source == 'readiness':
            if item['kind'] == 'status':
                self.status = item['data'][-1] if item['data'] else None
            return
        if source in ('L', 'R'):
            data = item['data']
            records = self.wheels[source]
            if item['kind'] != 'sample':
                # Diagnostic banners do not invalidate a valid wheel stream.
                if item['kind'] in ('err','warn','parse_error','stale'):
                    records.clear(); self.device_ms[source] = None
                return
            old = self.device_ms[source]
            self.device_ms[source] = data['device_ms']
            interval = None if old is None else ((data['device_ms']-old)&0xffffffff)/1000
            if interval is None or not 0 < interval <= .5 or not model.wheels[source]['valid']:
                records.clear()
            else:
                records.append((now,interval,data['delta_ticks']))
            return
        if source != 'imu' or model.bias is None:
            return
        if self.segment is not None and self.segment != model.yaw.segment:
            self.latest_anchor = self.latest_yaw = self.latest_anchor_time = None
            self.filters = [HeadingEKFObservation(), HeadingEKFObservation()]
        self.segment = model.yaw.segment
        rate = -(item['data'][1][2]-model.bias[2])
        for f in self.filters:
            f.observe_gyro(now,rate)
        if self.last_models is None or now-self.last_models >= .2:
            self.last_rates = self.model_rates(now)
            self.filters[1].observe_models(now,*self.last_rates)
            self.last_models = now
        q = model.gps_quality(now)
        count = model.gps['relposned_count']
        if q['position_healthy'] and q['heading_healthy'] and count != self.count:
            for f in self.filters:
                f.observe_heading(now,model.gps['heading_deg'],model.gps['relpos_heading_accuracy_deg'])
            self.latest_anchor = model.gps['heading_deg']
            self.latest_yaw = model.yaw.yaw
            self.latest_anchor_time = now
        self.count = count

    def snapshot(self, now, model):
        return dict(status='OBSERVATION_ONLY_NOT_CONTROL', valid_for_control=False,
                    ekf_gyro_gnss=self.filters[0].snapshot(now),
                    ekf_nominal_models=self.filters[1].snapshot(now),
                    latest_anchor_heading_deg=None if self.latest_anchor is None else (self.latest_anchor-(model.yaw.yaw-self.latest_yaw))%360,
                    latest_anchor_age_s=None if self.latest_anchor_time is None else now-self.latest_anchor_time,
                    wheel_rate_cw_dps=self.last_rates[0], steering_rate_cw_dps=self.last_rates[1],
                    model_rate_age_s=None if self.last_models is None else now-self.last_models,
                    nominal_geometry=dict(wheelbase_m=1.27,rear_track_m=.7366,max_steer_rad=.623,
                                          status='HISTORICAL_ASSUMPTIONS_NOT_CALIBRATED'),
                    note='Existing readiness status cadence is unchanged; stale steering observations are omitted.')


def boot_identity():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def position_heading_valid(nav, now):
    bearing = nav.get('position_heading')
    if (nav.get('position_heading_enabled') is not True
            or nav.get('position_confirmed') is not True
            or nav.get('position_assisted') is not False
            or nav.get('position_fix_quality') != 'RTK Fixed'
            or nav.get('heading_confirmed') is not False
            or nav.get('heading_assisted') is not True
            or not isinstance(bearing, dict)):
        return False
    values = [bearing.get(key) for key in
              ('heading_deg', 'fix_end_mono', 'forward_mps', 'distance_m', 'window_s')]
    if not all(finite(value) for value in values):
        return False
    heading, sample_time, forward, distance, window = values
    return (0 <= heading < 360 and 0 <= now - sample_time <= POSITION_HEADING_MAX_AGE_S
            and forward >= POSITION_HEADING_MIN_FORWARD_MPS
            and distance >= POSITION_HEADING_MIN_DISTANCE_M
            and abs(window - POSITION_HEADING_WINDOW_S) <= POSITION_HEADING_WINDOW_TOLERANCE_S)


def select_position_heading(nav, now):
    """Apply the deadline on the producer and consumer clocks.

    A current pose snapshot may straddle the deadline between producer writes.
    Each consumer can select its measured bearing at that instant, while the
    same freshness and assistance rules still apply.
    """
    since = nav.get('heading_loss_since')
    if (nav.get('position_heading_enabled') is True and nav.get('heading_assisted') is True
            and finite(since) and now - since >= ASSISTED_LIMIT_S):
        if nav.get('position_heading_requires_recovery') is False and position_heading_valid(nav, now):
            nav.update(heading_deg=nav['position_heading']['heading_deg'],
                       heading_source='LAT_LON_DERIVED', supported=True, reason='supported')
        else:
            nav.update(heading_source='UNAVAILABLE', supported=False,
                       reason='position_heading_unavailable')
    return nav


def read_navigation(now=None, path=NAVIGATION_PATH):
    """Read one atomic, same-boot producer statement; never reuse stale data."""
    try:
        raw = Path(path).read_text()
        # The producer can publish a new statement after the control tick starts.
        now = time.monotonic() if now is None else now
        data = json.loads(raw)
        if (data['schema'] != 1 or data['kind'] != 'phase1_navigation'
                or data['boot_id'] != boot_identity()
                or not 0 <= now-data['monotonic_s'] <= .25):
            return None
        if not all(finite(data[k]) for k in ('lat', 'lon', 'heading_deg', 'monotonic_s')):
            return None
        if not (-90 <= data['lat'] <= 90 and -180 <= data['lon'] <= 180
                and 0 <= data['heading_deg'] < 360):
            return None
        if any(type(data[k]) is not bool for k in
               ('supported', 'position_confirmed', 'position_assisted',
                'heading_confirmed', 'heading_assisted')):
            return None
        if data['heading_confirmed'] == data['heading_assisted']:
            return None
        if data['position_confirmed'] and data['position_assisted']: return None
        if data['position_assisted']:
            if data.get('position_assistance_enabled') is not True: return None
            if data['supported'] and (data.get('position_assistance_ready') is not True
                    or not isinstance(data.get('encoder_calibration_id'),str)
                    or len(data['encoder_calibration_id'])!=64
                    or not finite(data.get('odometry_age_s')) or not 0<=data['odometry_age_s']<=.25):
                return None
        nav = select_position_heading(data, now)
        nav['pose_read_monotonic_s'] = now
        return nav
    except (OSError, ValueError, KeyError, TypeError):
        return None

from tractor_rpi import position_gnss_protocol as protocol
from tractor_rpi.imu_sensor import (
    FIELDS as IMU_FIELDS, YawTracker, bias_statistics, finite,
)

PORTS = (6002, 6009, 6010, 6013)
LEFT_SERIAL = "5879620"
RIGHT_SERIAL = "F5CB3C7E51514A4E43202020FF142006"
PROVISIONAL_METRES_PER_SENSOR_REV = 1.59593
POSITION_IMU_FIELDS=IMU_FIELDS+("gnss_input_transport","gnss_position_age_s")


def parse_base_nmea(line):
    """Return a state patch only for a checksum-valid, supported sentence."""
    sentence = protocol.parse_checksum_valid_nmea_type(line)
    if sentence is None:
        return None
    try:
        fields = line.decode("ascii").strip().split("*", 1)[0].split(",")
        if sentence.endswith("GGA"):
            fix = int(fields[6])
            optional = lambda i, fn: fn(fields[i]) if len(fields)>i and fields[i] else None
            patch = {"fix_quality": protocol.FIX_QUALITY.get(fix, "Unknown"),
                     "base_numSV_used_gga": optional(7,int), "hdop": optional(8,float),
                     "diff_age": optional(13,float)}
            if fix in (1,2,4,5) and fields[2] and fields[4]:
                def coordinate(raw, direction, allowed):
                    if direction not in allowed:
                        raise ValueError("invalid coordinate direction")
                    value=float(raw); degrees=int(value/100); minutes=value-degrees*100
                    if not 0<=minutes<60:raise ValueError("invalid coordinate minutes")
                    result=degrees+minutes/60
                    return -result if direction in ("S","W") else result
                lat=coordinate(fields[2],fields[3],("N","S"))
                lon=coordinate(fields[4],fields[5],("E","W"))
                if not finite(lat) or not finite(lon) or not -90<=lat<=90 or not -180<=lon<=180:
                    raise ValueError("invalid coordinates")
                patch.update(lat=lat,lon=lon)
            if any(isinstance(v,float) and not finite(v) for v in patch.values()):return None
            return "gga",patch
        if sentence.endswith("RMC") and fields[2]=="A":
            speed=float(fields[7])*0.514444
            source="RMC"
        elif sentence.endswith("VTG"):
            speed=float(fields[7])/3.6
            source="VTG"
        else:return None
        if not finite(speed) or speed<0:return None
        return "speed",{"speed_mps":round(speed,3),"speed_source":source}
    except (IndexError,ValueError,UnicodeDecodeError):
        return None


def parse_encoder(line, expected_side):
    text=line.decode("ascii").strip()
    if not text or text.startswith("#"):return "banner",{"raw":text}
    pieces=text.split(",")
    if len(pieces)<3 or pieces[1]!=expected_side:raise ValueError("encoder side/schema mismatch")
    ms=int(pieces[2])
    if not 0<=ms<=0xFFFFFFFF:raise ValueError("invalid encoder device clock")
    if pieces[0] in ("ERR","WARN"):
        return pieces[0].lower(),{"device_ms":ms,"raw":text}
    if pieces[0]!="ENC" or len(pieces)!=8:raise ValueError("invalid ENC field count")
    pos,ticks=int(pieces[3]),int(pieces[5])
    values=[float(pieces[i]) for i in (4,6,7)]
    if not 0<=pos<16384 or not -8192<=ticks<=8192 or not all(finite(v) for v in values):
        raise ValueError("invalid encoder counts/numbers")
    return "sample",dict(device_ms=ms,position=pos,total_rot=values[0],delta_ticks=ticks,
                         reported_speed_mps=values[1],reported_delta_m=values[2],raw=text)


class PoseModel:
    def __init__(self, log, scales=None, calibration_id=None):
        self.log=log
        self.gps=protocol.initial_state()
        self.gps_times={}
        self.imu_start=None
        self.last_imu=None
        self.bias=None
        self.calibration_allowed=False
        self.calibration=None
        self.cal_gyro=[]; self.cal_accel=[]
        self.yaw=YawTracker()
        self.imu_count=0
        self.heading=None
        self.heading_anchor=None
        self.heading_anchor_count=None
        # 2026-11-30: align a delayed heading to its decode-time gyro yaw.
        # This is source-clock alignment, not receiver-epoch synchronization.
        self.heading_measurement_mono=None
        self.yaw_history=deque()
        # 2026-11-29: opt-in latest-native-anchor field comparison; default 5 s.
        self.heading_anchor_interval_s=5.
        self.origin=None
        self.position=None
        self.position_method="HELD_UNSUPPORTED"
        self.position_anchor=None
        self.travel_since_anchor=0.
        self.scales=scales or {"L":None,"R":None}
        self.calibration_id=calibration_id
        self.baseline_min_m = .8
        self.baseline_max_m = 1.3
        self.heading_masked = False
        # 2026-12-01: explicit Phase 2 opt-in; never changes raw GNSS copies.
        self.position_assistance_enabled = False
        self.position_heading_enabled = False
        self.position_heading_fixes = deque()
        self.position_masked = False
        self.position_odometry = {s: deque() for s in ('L', 'R')}
        self.odometry_path = deque()
        self.odometry_anchor = None
        self.odometry_last = None
        self.odometry_reset_time = -math.inf
        self.assisted_since = None
        self.heading_healthy_since = None
        self.heading_loss_since = None
        self.position_heading_requires_recovery = False
        self.wheels={side:dict(last=None,device_ms=None,valid=False,continuous=False,
                              pending=0.,provisional_total_m=0.,samples=0,discontinuities=0,
                              last_ticks=None,last_interval_ms=None,suppress_next=False,pending_samples=0,error_mono=-math.inf) for side in ("L","R")}

    def gps_quality(self, now):
        age=lambda key: now-self.gps_times[key] if key in self.gps_times else None
        position_age,heading_age=age("position"),age("heading")
        g=self.gps
        position=(position_age is not None and 0<=position_age<=1 and g["fix_quality"]=="RTK Fixed"
                  and finite(g["lat"]) and finite(g["lon"]))
        position = position and not self.position_masked
        heading=(heading_age is not None and 0<=heading_age<=1 and g["headValid"] is True
                 and g["carrier"]=="fixed" and g["relpos_valid"] is True and g["relpos_gnss_fix_ok"] is True
                 and g['relpos_diff_solution'] is True and g['relpos_moving'] is True
                 and g["relpos_ref_pos_miss"] is False and g["relpos_ref_obs_miss"] is False
                 and finite(g["relpos_heading_accuracy_deg"]) and 0<=g["relpos_heading_accuracy_deg"]<=1
                 and finite(g["relpos_length_m"]) and self.baseline_min_m<=g["relpos_length_m"]<=self.baseline_max_m
                 and finite(g["heading_deg"]) and 0<=g["heading_deg"]<360)
        heading = heading and not self.heading_masked
        if g.get('fatal_error'):
            position = heading = False
        return dict(position_healthy=bool(position),heading_healthy=bool(heading),
                    position_age_s=position_age,heading_age_s=heading_age)

    def apply_gps(self, event):
        kind,data=event["kind"],event["data"]
        mono,utc=event["mono"],event["utc"]
        if kind in ("gga","speed"):
            self.gps.update(data)
            if kind=="gga":
                self.gps["timestamp"]=utc
                if "lat" in data:self.gps_times["position"]=mono
                if self.position_heading_enabled:
                    self.record_position_heading_fix(mono, data)
            else:
                self.gps["speed_timestamp"]=utc; self.gps["speed_update_count"]+=1
        elif kind=="heading":
            self.gps.update(headValid=data["headValid"],carrier=data["carrier"],
                relposned_timestamp=utc,relposned_itow_ms=data["iTOW_ms"],relpos_length_m=data["length_m"],
                relpos_heading_accuracy_deg=data["accHead_deg"],relpos_gnss_fix_ok=data["gnssFixOK"],
                relpos_diff_solution=data["diffSoln"],relpos_valid=data["relPosValid"],
                relpos_moving=data["isMoving"],relpos_ref_pos_miss=data["refPosMiss"],
                relpos_ref_obs_miss=data["refObsMiss"],relpos_normalized=data["relPosNormalized"],timestamp=utc)
            self.gps["relposned_count"]+=1
            value=protocol.expected_heading_error_deg(data)
            self.gps["expectedErrDeg"]=value if finite(value) else None
            if data["headValid"]:self.gps["heading_deg"]=data["heading_deg"]
            self.gps_times["heading"]=mono
        elif kind=="satellites":
            prefix=event["source"]+"_"
            self.gps.update({prefix+key:value for key,value in data.items()})
            self.gps[prefix+"satellite_timestamp"]=utc
        elif kind=="heading_nmea":
            self.gps["heading_nmea_count"]+=1
            self.gps["heading_nmea_last_type"]=data
            self.gps["heading_nmea_timestamp"]=utc
            counts=self.gps["heading_nmea_types"]
            counts[data]=counts.get(data,0)+1
        self.correct_from_gnss(mono)

    def correct_from_gnss(self, now):
        quality=self.gps_quality(now)
        g=self.gps
        if quality["position_healthy"] and self.position_anchor!=self.gps_times["position"]:
            if self.origin is None:self.origin=(g["lat"],g["lon"])
            self.position=(g["lat"],g["lon"])
            self.position_method="GNSS"
            self.position_anchor=self.gps_times["position"]
            self.travel_since_anchor=0.
            for wheel in self.wheels.values():wheel["pending"]=0.;wheel["pending_samples"]=0
        # Native count prevents repeatedly anchoring to the same 20 Hz snapshot.
        if (self.bias is not None and self.last_imu is not None
            and (quality["position_healthy"] or self.position_assistance_enabled) and quality["heading_healthy"]
            and (self.heading_anchor is None or now-self.heading_anchor>=self.heading_anchor_interval_s)
            and self.heading_anchor_count!=g["relposned_count"]):
            source_time=self.gps_times['heading']
            source_yaw=self.yaw_at(source_time)
            if source_yaw is None:return  # Never turn a stale sample into a new anchor.
            self.heading=(g["heading_deg"]-(self.yaw.yaw-source_yaw))%360
            self.heading_anchor=now
            self.heading_measurement_mono=source_time
            self.heading_anchor_count=g["relposned_count"]
            self.log("events",dict(event="shadow_heading_anchor",mono=now,
                heading_deg=self.heading,gnss_heading_deg=g['heading_deg'],
                gnss_heading_timestamp=g["relposned_timestamp"],
                heading_measurement_mono=source_time,measurement_age_s=now-source_time,
                note="Source-time gyro alignment; not hardware epoch synchronization"))

    def yaw_at(self, source_time):
        """Interpolate within the current continuous yaw segment, max 30 ms edge."""
        if not self.yaw_history:
            # Before first integration, a simultaneous heading/IMU state is safe.
            return self.yaw.yaw if self.last_imu is not None and abs(source_time-self.last_imu)<=.03 else None
        previous=None
        for t,yaw in self.yaw_history:
            if t>=source_time:
                if previous is None:return yaw if t-source_time<=.03 else None
                pt,py=previous
                return py+(yaw-py)*(source_time-pt)/(t-pt) if t>pt else yaw
            previous=(t,yaw)
        return previous[1] if source_time-previous[0]<=.03 else None

    def apply_imu(self, event):
        mono=event["mono"]
        raw,gyro,accel=event["data"]
        if self.imu_start is None:self.imu_start=mono
        delta=0. if self.last_imu is None else mono-self.last_imu
        if delta<0:raise ValueError("out-of-order IMU samples")
        self.last_imu=mono
        phase=("waiting_stationary" if self.bias is None and not self.calibration_allowed else
               "settling" if mono-self.imu_start<1 else "calibration" if self.bias is None else "observation")
        if phase=="calibration":
            self.cal_gyro.append(gyro);self.cal_accel.append(accel)
            if mono-self.imu_start>=11:
                means,std=bias_statistics(self.cal_gyro)
                accel_std=[statistics.stdev(a) for a in zip(*self.cal_accel)]
                magnitude=statistics.mean(math.sqrt(sum(v*v for v in a)) for a in self.cal_accel)
                if len(self.cal_gyro)<800 or max(std)>.5 or max(abs(v) for v in means)>5 or max(accel_std)>.03 or not .85<=magnitude<=1.15:
                    raise RuntimeError("Stationary IMU calibration failed; keep engine off and retry")
                self.bias=means
                self.calibration=dict(samples=len(self.cal_gyro),bias_dps=means,stddev_dps=std,
                                      accel_stddev_g=accel_std,accel_mean_magnitude_g=magnitude)
                self.log("events",dict(event="imu_calibration_passed",mono=mono,**self.calibration))
        row=dict(utc=event["utc"],monotonic_s=mono,sample=self.imu_count,phase=phase,dt_s=delta,
                 gnss_socket_available=None,gnss_packet_age_s=None,gnss_input_transport="direct_serial",
                 gnss_position_age_s=self.gps_quality(mono)["position_age_s"],
                 gnss_heading_age_s=self.gps_quality(mono)["heading_age_s"],
                 gnss_heading_usable=int(all(self.gps_quality(mono)[k] for k in ("position_healthy","heading_healthy"))))
        self.imu_count+=1
        row.update(zip(IMU_FIELDS[6:12],raw));row.update(zip(IMU_FIELDS[12:15],gyro));row.update(zip(IMU_FIELDS[15:18],accel))
        for key in IMU_FIELDS:
            if key.startswith("gnss_") and key[5:] in self.gps:row[key]=self.gps[key[5:]]
        if phase=="observation":
            corrected=[v-b for v,b in zip(gyro,self.bias)]
            row.update(zip(IMU_FIELDS[18:21],corrected))
            previous=self.yaw.yaw
            healthy=self.gps_quality(mono)
            gap,compass=self.yaw.update(corrected[2],delta,self.gps["heading_deg"] if healthy["position_healthy"] and healthy["heading_healthy"] else None)
            if gap:
                if self.position_assistance_enabled: self.reset_position_odometry(mono)
                self.heading=None;self.heading_anchor=None
                self.heading_measurement_mono=None;self.yaw_history.clear()
                self.log("events",dict(event="imu_gap",mono=mono,dt_s=delta,segment=self.yaw.segment))
            elif self.heading is not None:self.heading=(self.heading-(self.yaw.yaw-previous))%360
            self.yaw_history.append((mono,self.yaw.yaw))
            while self.yaw_history and mono-self.yaw_history[0][0]>2:self.yaw_history.popleft()
            self.correct_from_gnss(mono)
            error=None if compass is None or not row["gnss_heading_usable"] else (compass-self.gps["heading_deg"]+180)%360-180
            row.update(timing_gap=int(gap),relative_yaw_ccw_deg=self.yaw.yaw,yaw_segment=self.yaw.segment,
                       imu_compass_once_anchored_deg=compass,imu_minus_gnss_deg=error)
        self.log("imu",row)

    def apply_encoder(self, event):
        side=event["source"];wheel=self.wheels[side]
        data,kind,mono=event["data"],event["kind"],event["mono"]
        if kind!="sample":
            if kind in ("err","warn","parse_error","stale"):
                if self.position_assistance_enabled: self.reset_position_odometry(mono)
                wheel.update(valid=False,continuous=False,pending=0.,pending_samples=0,suppress_next=True,error_mono=mono)
                wheel["discontinuities"]+=1
            self.log("events",dict(event="encoder_"+kind,side=side,mono=mono,data=data))
            return
        ms=data["device_ms"]
        device_delta=None if wheel["device_ms"] is None else (ms-wheel["device_ms"])&0xFFFFFFFF
        contiguous=(wheel["last"] is not None and mono-wheel["last"]<=.5 and
                    device_delta is not None and 0<device_delta<=500 and not wheel["suppress_next"])
        delta_m=data["delta_ticks"]/16384*(self.scales[side] or PROVISIONAL_METRES_PER_SENSOR_REV)
        # WARN substitutes reported speed but leaves raw distance unchanged.
        # Never turn a flagged/discontinuous increment into trusted odometry.
        if contiguous:
            wheel["provisional_total_m"]+=delta_m
            wheel["pending"]+=delta_m
            wheel["pending_samples"]+=1
        elif wheel["last"] is not None:
            wheel["discontinuities"]+=1
            wheel.update(pending=0.,pending_samples=0,continuous=False,error_mono=mono)
        wheel.update(last=mono,device_ms=ms,valid=contiguous,suppress_next=False,
                     last_ticks=data["delta_ticks"],last_interval_ms=device_delta)
        wheel["samples"]+=1
        quality=self.gps_quality(mono)
        if contiguous and quality["position_healthy"] and self.position_anchor is not None and self.position_anchor>=wheel["error_mono"]:
            wheel["continuous"]=True
        self.log("encoders",dict(utc=event["utc"],monotonic_s=mono,side=side,
            contiguous=int(contiguous),scale_calibrated=int(self.scales[side] is not None),
            computed_delta_m=delta_m,**data))
        if self.position_assistance_enabled:
            self.update_position_odometry(side, mono, delta_m, contiguous)
        if all(w["valid"] and w["continuous"] and w["pending_samples"]>0 and mono-w["last"]<=.5 for w in self.wheels.values()):
            if all(self.scales.values()) and self.heading is not None and self.position is not None:
                distance=sum(w["pending"] for w in self.wheels.values())/2
                lat,lon=self.position
                angle=math.radians(self.heading)
                self.position=(lat+distance*math.cos(angle)/110540,
                               lon+distance*math.sin(angle)/(111320*math.cos(math.radians(lat))))
                self.position_method="CALIBRATED_WHEEL_IMU_EXPERIMENT"
                self.travel_since_anchor+=abs(distance)
            for w in self.wheels.values():w["pending"]=0.;w["pending_samples"]=0

    def reset_position_odometry(self, now):
        """A missing increment cannot be recovered by treating it as zero."""
        for history in self.position_odometry.values(): history.clear()
        self.odometry_path.clear()
        self.odometry_anchor = self.odometry_last = None
        self.odometry_reset_time = now

    @staticmethod
    def interpolate(history, when):
        """No extrapolation of wheel distance or motion across a data gap."""
        if not history or when < history[0][0] or when > history[-1][0]: return None
        previous = history[0]
        for current in history:
            if current[0] >= when:
                if current[0] == previous[0]: return current[1:]
                f = (when-previous[0])/(current[0]-previous[0])
                return tuple(a+f*(b-a) for a,b in zip(previous[1:],current[1:]))
            previous = current

    def update_position_odometry(self, side, now, distance, contiguous):
        """2026-12-01: align asynchronous wheel totals on a common time line.

        Signed mean wheel travel follows source-time gyro-aligned heading. The
        Fixed anchor is interpolated onto that same time line; GNSS corrections
        never discard wheel increments merely because their arrivals overlap.
        Estimates retain the GNSS antenna reference (no surveyed lever arm).
        """
        if not contiguous:
            self.reset_position_odometry(now)
        history = self.position_odometry[side]
        total = (history[-1][1] if history else 0.) + (distance if contiguous else 0.)
        history.append((now,total))
        for h in self.position_odometry.values():
            while len(h)>2 and now-h[1][0]>8: h.popleft()
        if not all(self.position_odometry.values()): return
        common = min(h[-1][0] for h in self.position_odometry.values())
        start = max(h[0][0] for h in self.position_odometry.values())
        if common < start: return
        values = [self.interpolate(h,common)[0] for h in self.position_odometry.values()]
        if self.odometry_last is None:
            self.odometry_last = (common,*values)
            self.odometry_path.append((common,0.,0.))
        elif common > self.odometry_last[0]:
            old,l,r = self.odometry_last
            mid = (common+old)/2
            yaw = self.yaw_at(mid)
            q = self.quality(now)
            if (common-old>.5 or yaw is None or not q['imu_fresh'] or not q['imu_calibrated']
                    or self.heading is None or not all(self.scales.values())):
                self.reset_position_odometry(now)
                return
            heading = math.radians(self.heading+self.yaw.yaw-yaw)
            travel = ((values[0]-l)+(values[1]-r))/2
            _,north,east = self.odometry_path[-1]
            self.odometry_path.append((common,north+travel*math.cos(heading),east+travel*math.sin(heading)))
            self.odometry_last = (common,*values)
        while len(self.odometry_path)>2 and now-self.odometry_path[1][0]>8:
            self.odometry_path.popleft()
        self.anchor_position_odometry(now)

    def anchor_position_odometry(self, now):
        if not self.gps_quality(now)['position_healthy']: return
        source = self.gps_times.get('position')
        if source is None or source < self.odometry_reset_time: return
        offset = self.interpolate(self.odometry_path,source)
        if offset is not None:
            self.odometry_anchor = (source,self.gps['lat'],self.gps['lon'],*offset)

    def assisted_position(self, now):
        self.anchor_position_odometry(now)
        q = self.quality(now)
        if (not self.odometry_anchor or not self.odometry_path or not q['imu_fresh']
                or not q['imu_calibrated'] or not all(v['fresh'] and v['valid'] and v['continuous']
                    and v['scale_calibrated'] for v in q['encoders'].values())):
            return None
        t,n,e = self.odometry_path[-1]
        if not 0<=now-t<=.25: return None
        at,lat,lon,an,ae = self.odometry_anchor
        if abs(lat)>=85: return None
        return dict(lat=lat+(n-an)/110540,
                    lon=lon+(e-ae)/(111320*math.cos(math.radians(lat))),
                    measurement_age_s=now-t,anchor_age_s=now-at)

    def record_position_heading_fix(self, now, data):
        fixes = self.position_heading_fixes
        lat, lon = data.get('lat'), data.get('lon')
        if (data.get('fix_quality') != 'RTK Fixed' or not finite(lat) or not finite(lon)
                or self.gps.get('fatal_error') or self.position_masked):
            fixes.clear()
            return
        if fixes and not 0 < now - fixes[-1][0] <= POSITION_HEADING_MAX_AGE_S:
            fixes.clear()
        fixes.append((now, lat, lon))
        keep_s = POSITION_HEADING_WINDOW_S + POSITION_HEADING_WINDOW_TOLERANCE_S + POSITION_HEADING_MAX_AGE_S
        while now - fixes[0][0] > keep_s:
            fixes.popleft()

    def estimate_position_heading(self, now, quality):
        if not quality['position_healthy']:
            return None, 'position_not_fixed'
        if not all(w['fresh'] and w['valid'] and w['continuous'] and w['scale_calibrated']
                   for w in quality['encoders'].values()):
            return None, 'wheel_data_unavailable'
        histories = tuple(self.position_odometry.values())
        if not all(histories):
            return None, 'wheel_history_unavailable'
        wheel_start = max(history[0][0] for history in histories)
        wheel_end = min(history[-1][0] for history in histories)
        fixes = [fix for fix in self.position_heading_fixes if wheel_start <= fix[0] <= wheel_end]
        if not fixes or not 0 <= now - fixes[-1][0] <= POSITION_HEADING_MAX_AGE_S:
            return None, 'no_recent_synchronized_fix'
        end, lat, lon = fixes[-1]
        begin, start_lat, start_lon = min(
            fixes, key=lambda fix: abs(end - fix[0] - POSITION_HEADING_WINDOW_S))
        window = end - begin
        if abs(window - POSITION_HEADING_WINDOW_S) > POSITION_HEADING_WINDOW_TOLERANCE_S:
            return None, 'insufficient_continuous_history'
        signed_distance = sum(self.interpolate(history, end)[0] - self.interpolate(history, begin)[0]
                              for history in histories) / 2
        forward = signed_distance / window
        if forward < POSITION_HEADING_MIN_FORWARD_MPS:
            return None, 'forward_speed_below_minimum'
        north = (lat - start_lat) * 110540.
        east = ((lon - start_lon + 180) % 360 - 180) * 111320. * math.cos(
            math.radians((lat + start_lat) / 2))
        distance = math.hypot(north, east)
        if distance < POSITION_HEADING_MIN_DISTANCE_M:
            return None, 'fix_displacement_below_minimum'
        return dict(heading_deg=math.degrees(math.atan2(east, north)) % 360,
                    fix_end_mono=end, forward_mps=forward, distance_m=distance,
                    window_s=window), 'qualified'

    def quality(self, now):
        return dict(**self.gps_quality(now),imu_fresh=self.last_imu is not None and 0<=now-self.last_imu<=.1,
                    imu_calibrated=self.bias is not None,
                    encoders={s:dict(fresh=w["last"] is not None and 0<=now-w["last"]<=.5,
                                     valid=w["valid"],continuous=w["continuous"],samples=w["samples"],
                                     scale_calibrated=self.scales[s] is not None,discontinuities=w["discontinuities"])
                              for s,w in self.wheels.items()})

    def snapshot(self, now):
        q=self.quality(now)
        supported=q["position_healthy"] or (all(v["fresh"] and v["valid"] and v["continuous"] and v["scale_calibrated"] for v in q["encoders"].values()) and q["imu_fresh"] and self.heading is not None)
        imu_heading=q["imu_fresh"] and q["imu_calibrated"] and self.heading is not None
        heading=self.heading if imu_heading else self.gps["heading_deg"] if q["heading_healthy"] else self.heading
        return dict(schema=1,status="SHADOW_ONLY_DRAFT_UNTESTED",valid_for_control=False,
            position=None if self.position is None else dict(lat=self.position[0],lon=self.position[1],frame="WGS84"),
            heading_deg=heading,heading_supported=bool(imu_heading or q["heading_healthy"]),
            heading_mode="GNSS_ANCHORED_IMU_EXPERIMENT" if imu_heading else "GNSS" if q["heading_healthy"] else "HELD_UNSUPPORTED",
            position_supported=bool(supported),position_mode=self.position_method if supported else "HELD_UNSUPPORTED",
            heading_anchor_age_s=None if self.heading_anchor is None else now-self.heading_anchor,
            heading_measurement_age_s=None if self.heading_measurement_mono is None else now-self.heading_measurement_mono,
            heading_alignment='SOURCE_TIME_GYRO_ALIGNED',
            position_anchor_age_s=None if self.position_anchor is None else now-self.position_anchor,
            calibrated_travel_since_position_anchor_m=self.travel_since_anchor,
            uncertainty=dict(quantified=False,position_m=None,heading_deg=None),
            quality=q,encoder_calibration_id=self.calibration_id,
            note="Not fused into legacy ports; decode-time heading alignment remains experimental")

    def navigation(self, now):
        """GNSS pose or explicitly enabled wheel/IMU position and gyro heading.

        Loss time, rather than the last five-second correction, starts the budget.
        Five seconds of both confirmed sources clears a Phase 2 incident. Expiry
        remains latched by the supervisor until an acknowledged stopped Pause.
        """
        q = self.quality(now)
        confirmed = q['heading_healthy'] and (q['position_healthy'] or not self.position_assistance_enabled)
        if confirmed:
            if self.heading_healthy_since is None:
                self.heading_healthy_since = now
            if now-self.heading_healthy_since >= 5:
                self.assisted_since = None
        else:
            self.heading_healthy_since = None
            if self.assisted_since is None:
                self.assisted_since = now
        assisted = not q['heading_healthy']
        position_assisted = self.position_assistance_enabled and not q['position_healthy']
        if q['heading_healthy']:
            self.position_heading_requires_recovery = False
            if self.assisted_since is None:
                self.heading_loss_since = None
        elif self.heading_loss_since is None and self.heading_anchor is not None:
            self.heading_loss_since = now
        gyro_ok = (q['imu_fresh'] and q['imu_calibrated']
                   and self.heading_anchor is not None and finite(self.heading))
        heading = self.heading if assisted else self.gps['heading_deg']
        elapsed = None if self.assisted_since is None else now-self.assisted_since
        heading_elapsed = elapsed
        if self.position_heading_enabled and assisted and self.heading_loss_since is not None:
            heading_elapsed = now - self.heading_loss_since
        estimate = self.assisted_position(now) if self.position_assistance_enabled else None
        supported = bool((q['position_healthy'] or (position_assisted and estimate is not None)) and
                         (q['heading_healthy'] or (gyro_ok and heading_elapsed < ASSISTED_LIMIT_S)))
        if position_assisted and (elapsed is None or elapsed >= ASSISTED_LIMIT_S): supported = False
        lat,lon = self.gps['lat'],self.gps['lon']
        if position_assisted and estimate is not None: lat,lon = estimate['lat'],estimate['lon']
        expired = ((assisted and heading_elapsed >= ASSISTED_LIMIT_S)
                   or (position_assisted and elapsed is not None and elapsed >= ASSISTED_LIMIT_S))
        reason = ('assistance_expired' if expired
                  else 'position_unsupported' if not q['position_healthy'] and not (position_assisted and estimate)
                  else 'heading_unsupported' if not (q['heading_healthy'] or gyro_ok)
                  else 'supported')
        nav = dict(schema=1, kind='phase1_navigation', monotonic_s=now,
                    lat=lat, lon=lon, heading_deg=heading,
                    position_confirmed=q['position_healthy'], position_assisted=position_assisted,
                    heading_confirmed=q['heading_healthy'], heading_assisted=assisted,
                    assisted_since=self.assisted_since, assisted_elapsed_s=elapsed,
                    supported=supported, speed_mps=ASSISTED_SPEED_MPS,
                    assisted_limit_s=ASSISTED_LIMIT_S,heading_alignment='SOURCE_TIME_GYRO_ALIGNED',
                    heading_anchor_age_s=None if self.heading_anchor is None else now-self.heading_anchor,
                    heading_measurement_age_s=None if self.heading_measurement_mono is None else now-self.heading_measurement_mono,
                    position_age_s=q['position_age_s'], heading_age_s=q['heading_age_s'],
                    position_assistance_enabled=self.position_assistance_enabled,
                    position_assistance_ready=estimate is not None,
                    position_source='ENCODER_ASSISTED' if position_assisted else 'GNSS',
                    position_fix_quality=self.gps['fix_quality'],
                    position_anchor_age_s=None if estimate is None else estimate['anchor_age_s'],
                    odometry_age_s=None if estimate is None else estimate['measurement_age_s'],
                    encoder_calibration_id=self.calibration_id,
                    reason=reason,
                    heading_source='IMU_ASSISTED' if assisted and supported else
                    'UNAVAILABLE' if assisted else 'GNSS')
        if self.position_heading_enabled:
            bearing, bearing_reason = self.estimate_position_heading(now, q)
            nav.update(position_heading_enabled=True, position_heading=bearing,
                       position_heading_reason=bearing_reason,
                       heading_loss_since=self.heading_loss_since,
                       position_heading_requires_recovery=self.position_heading_requires_recovery,
                       imu_heading_deg=self.heading if gyro_ok else None)
            select_position_heading(nav, now)
            if nav['reason'] == 'position_heading_unavailable':
                self.position_heading_requires_recovery = True
                nav['position_heading_requires_recovery'] = True
        return nav
