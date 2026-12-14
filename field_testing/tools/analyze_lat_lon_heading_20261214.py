"""Compare causal position bearings with healthy dual-F9P heading in a field archive."""

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict, deque
from datetime import datetime
import hashlib
from operator import itemgetter
import json
import math
from pathlib import Path
import statistics


WINDOWS = (0.4, 0.8, 1.2, 2.0)
MIN_SPEED_MPS = 0.1
MIN_CHORD_M = 0.10
MAX_POSITION_GAP_S = 0.45
WINDOW_TOLERANCE_S = 0.15
MAX_HEADING_AGE_S = 0.30
EARTH_RADIUS_M = 6_371_008.8


def timestamp(value):
    return datetime.fromisoformat(value).timestamp()


def source_manifest(root):
    # Multiple archives can be made on one date. The newest manifest covers
    # the daily inputs used here.
    manifests = sorted(root.glob('shutdown_evidence_*/DAILY_SHA256SUMS'))
    if not manifests:
        raise ValueError('Missing evidence DAILY_SHA256SUMS')
    manifest = manifests[-1]
    return dict((name, digest) for digest, name in
                (line.split('  ', 1) for line in manifest.read_text().splitlines()))


def read_channel(root, channel, manifest):
    for path in sorted(root.glob(f'telemetry_*/{channel}.jsonl')):
        name = path.relative_to(root).as_posix()
        with path.open('rb') as stream:
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        if digest != manifest.get(name):
            raise ValueError(f'Input does not match daily manifest: {name}')
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                frame = json.loads(line)
                yield timestamp(frame['utc']), frame['payload']


def angle_error(angle, reference):
    return (angle - reference + 180) % 360 - 180


def position_bearing(first, last):
    """Local tangent-plane chord from two WGS84 points in degrees true."""
    lat0, lon0 = first
    lat1, lon1 = last
    north = math.radians(lat1 - lat0) * EARTH_RADIUS_M
    east = (math.radians(angle_error(lon1, lon0)) * EARTH_RADIUS_M
            * math.cos(math.radians((lat0 + lat1) / 2)))
    return math.degrees(math.atan2(east, north)) % 360, math.hypot(east, north)


def fixed_position(record):
    return (record.get('fix_quality') == 'RTK Fixed' and not record.get('fatal_error')
            and all(isinstance(record.get(key), (float, int)) and math.isfinite(record[key])
                    for key in ('lat', 'lon')))


def healthy_heading(record):
    return (not record.get('fatal_error') and record.get('headValid') is True
            and record.get('carrier') == 'fixed'
            and all(record.get(flag) is True for flag in
                    ('relpos_gnss_fix_ok', 'relpos_diff_solution',
                     'relpos_valid', 'relpos_moving'))
            and all(record.get(flag) is False for flag in
                    ('relpos_ref_pos_miss', 'relpos_ref_obs_miss'))
            and within(record.get('relpos_length_m'), 0.8, 1.3)
            and within(record.get('relpos_heading_accuracy_deg'), 0, 1)
            and within(record.get('heading_deg'), 0, 360))


def within(value, lower, upper):
    return isinstance(value, (int, float)) and lower <= value <= upper


def preceding(times, values, t, max_age):
    index = bisect_right(times, t) - 1
    return values[index] if index >= 0 and t - times[index] <= max_age else None


class PositionCourse:
    """Estimate a trailing direction of travel with fresh, uninterrupted fixes."""

    def __init__(self):
        self.fixes = deque()

    def add(self, t, record):
        if not fixed_position(record):
            self.fixes.clear()
            return False
        point = record['lat'], record['lon']
        if self.fixes and point == self.fixes[-1][1]:
            # The recorder repeats the latest position in successive snapshots.
            return False
        if self.fixes and not 0 < t - self.fixes[-1][0] <= MAX_POSITION_GAP_S:
            self.fixes.clear()
        self.fixes.append((t, point))
        while t - self.fixes[0][0] > max(WINDOWS) + WINDOW_TOLERANCE_S:
            self.fixes.popleft()
        return True

    def estimates(self):
        end, point = self.fixes[-1]
        for window in WINDOWS:
            start, previous = min(self.fixes, key=lambda fix: abs(fix[0] - (end - window)))
            if abs(end - start - window) <= WINDOW_TOLERANCE_S:
                bearing, chord = position_bearing(previous, point)
                if chord >= MIN_CHORD_M:
                    yield window, bearing, (start + end) / 2


def describe(values):
    if not values:
        return '—'
    absolute = sorted(map(abs, values))
    p95 = absolute[math.ceil(.95 * len(absolute)) - 1]
    return f'{statistics.median(absolute):.1f}° / {p95:.1f}°'


def adequately_moving(record, t):
    speed = record.get('speed_mps')
    stamp = record.get('speed_timestamp')
    return (speed is not None and math.isfinite(speed) and speed > MIN_SPEED_MPS
            and stamp is not None and 0 <= t - timestamp(stamp) <= 1.0)


def compare(gnss, status, end):
    status_times = [t for t, _ in status]
    outputs = [record.get('rpi_arbitrator', {}).get('actual_serial_output')
               for _, record in status]
    start = next(t for t, output in zip(status_times, outputs) if output == 'AUTO_MPS')
    if end <= start:
        raise ValueError('End time must follow the first actual AUTO sample')
    # Each native heading is included once. Include invalid reports explicitly
    # so a previously valid heading cannot be carried through an outage.
    headings = {timestamp(record['relposned_timestamp']):
                record['heading_deg'] if healthy_heading(record) else None
                for _, record in gnss if record.get('relposned_timestamp')}
    heading_times = sorted(headings)
    angles = [headings[t] for t in heading_times]
    valid_times = [t for t in heading_times if t >= start and headings[t] is not None]
    final_loss = next((t for t in heading_times if t > valid_times[-1]), None) if valid_times else None

    def heading_at(t):
        return preceding(heading_times, angles, t, MAX_HEADING_AGE_S)

    course = PositionCourse()
    counts = Counter()
    errors = defaultdict(list)
    last_comparable = None
    for t, record in gnss:
        if not start <= t <= end:
            continue
        counts['snapshots'] += 1
        if not course.add(t, record):
            continue
        counts['position updates'] += 1
        if not adequately_moving(record, t):
            continue
        after_loss = final_loss is not None and t >= final_loss
        if after_loss:
            counts['moving fixes after final loss'] += 1
        mode = preceding(status_times, outputs, t, .25)
        if mode == 'AUTO_MPS':
            counts['moving AUTO fixes'] += 1
        reference = heading_at(t)
        if reference is not None:
            last_comparable = t
            if mode == 'AUTO_MPS':
                counts['healthy AUTO references'] += 1
        earlier = heading_at(t - 1)
        turn_rate = abs(angle_error(reference, earlier)) if None not in (reference, earlier) else None
        for window, angle, midpoint in course.estimates():
            if reference is None:
                counts[window, 'unreferenced'] += 1
                if after_loss:
                    counts[window, 'final loss'] += 1
                continue
            endpoint_error = angle_error(angle, reference)
            errors[window, 'all'].append(endpoint_error)
            if mode != 'AUTO_MPS':
                continue
            errors[window, 'AUTO'].append(endpoint_error)
            if turn_rate is not None:
                if turn_rate <= 10:
                    errors[window, 'straight'].append(endpoint_error)
                elif turn_rate >= 20:
                    errors[window, 'turn'].append(endpoint_error)
            mid_heading = heading_at(midpoint)
            if mid_heading is not None:
                errors[window, 'midpoint pair endpoint'].append(endpoint_error)
                errors[window, 'midpoint'].append(angle_error(angle, mid_heading))
    return start, counts, errors, last_comparable, final_loss


def report(root, start, end, counts, errors, last_comparable, final_loss, zone, manifest):
    local = lambda t: datetime.fromtimestamp(t, zone).isoformat(timespec='milliseconds')
    rows = [
        '# December 13 North mission position-derived heading',
        '',
        f'Analysis ran from first actual AUTO at **{local(start)}** '
        f'through **{local(end)}**.',
        f'Inputs came from the verified daily capture `{root.name}`, using the recorded '
        'GNSS and bridge status streams. Input files were checked against DAILY_SHA256SUMS.',
        f'The 20 Hz stream contained **{counts["snapshots"]:,} snapshots** and '
        f'**{counts["position updates"]:,} distinct-coordinate updates with RTK Fixed**.',
        f'There were **{counts["moving AUTO fixes"]:,}** distinct Fixed moving AUTO updates, '
        f'of which **{counts["healthy AUTO references"]:,}** had healthy F9P heading.',
        '',
        '## Endpoint accuracy by trailing window',
        '',
        'Errors are shown as **median absolute / 95th percentile absolute**. The endpoint '
        'reference scores the estimate at the time a controller could receive it. The '
        'straight and turn columns use actual AUTO samples with at most 10° or at least '
        '20° of F9P heading change, respectively, over the preceding second.',
        '',
        '| Window | All modes pairs | All modes error | AUTO pairs | AUTO error | Straight AUTO error (n) | Turning AUTO error (n) |',
        '|---:|---:|---:|---:|---:|---:|---:|',
    ]
    for w in WINDOWS:
        all_modes = errors[w, 'all']
        auto = errors[w, 'AUTO']
        straight, turn = errors[w, 'straight'], errors[w, 'turn']
        rows.append(f'| {w:.1f} s | {len(all_modes):,} | {describe(all_modes)} | {len(auto):,} | '
                    f'{describe(auto)} | {describe(straight)} ({len(straight):,}) | '
                    f'{describe(turn)} ({len(turn):,}) |')
    rows += [
        '',
        '## Time alignment and heading outage',
        '',
        'The chord spans several fixes and represents past motion. The midpoint '
        'comparison below uses a past F9P reading near the middle of that same chord. '
        'End and midpoint columns use the same subset of AUTO estimates.',
        '',
        '| Window | AUTO pairs | Endpoint error | Midpoint error | Unreferenced estimates, all modes | Estimates after final loss |',
        '|---:|---:|---:|---:|---:|---:|',
    ]
    for w in WINDOWS:
        endpoint, midpoint = errors[w, 'midpoint pair endpoint'], errors[w, 'midpoint']
        rows.append(f'| {w:.1f} s | {len(midpoint):,} | {describe(endpoint)} | '
                    f'{describe(midpoint)} | {counts[w, "unreferenced"]:,} | {counts[w, "final loss"]:,} |')
    if last_comparable is not None:
        rows += ['', f'The last moving Fixed position update with a healthy heading reference '
                 f'in the window was **{local(last_comparable)}**.']
    if final_loss is not None:
        rows += ['', f'The first failed heading measurement in the unrecovered loss was '
                 f'**{local(final_loss)}**. There were **{counts["moving fixes after final loss"]:,}** '
                 'moving Fixed position updates after it. These include residual movement '
                 'after the bridge switched to PAUSE.']
    rows += [
        '',
        '## Method and limits',
        '',
        f'- Use one observation per changed coordinate, fresh recorded speed over '
        f'{MIN_SPEED_MPS:.2f} m/s, a chord at least {MIN_CHORD_M:.2f} m long, and preceding '
        f'position samples within {WINDOW_TOLERANCE_S:.2f} s of each target window. '
        f'Reset position history after loss of RTK Fixed or a gap over {MAX_POSITION_GAP_S:.2f} s '
        'between changed coordinates.',
        f'- Join by recorded timing and use only preceding heading measurements no more '
        f'than {MAX_HEADING_AGE_S:.2f} s old. Require valid Fixed heading, valid moving baseline '
        'of 0.80–1.30 m, and reported accuracy at or below 1°. The exact native GGA fix epoch '
        'is unavailable in this capture, so position times are first observation in the 20 Hz stream.',
        '- AUTO rows use actual bridge output. All-mode rows do not exclude reversing. '
        'No body heading is inferred from reverse movement.',
        '- The bearing describes how the position antenna moved. Steering in a tight curve '
        'and the antenna offset from the tractor reference point can separate that bearing '
        'from the measured orientation. Reported accuracy is agreement with the F9P reference.',
        '- Estimates without a healthy heading reference demonstrate availability only. '
        'Overlapping windows are correlated. The offline analysis has no control authority.',
        '',
        '## Source SHA-256 hashes',
        '',
    ]
    for name, digest in sorted(manifest.items()):
        if name.endswith(('/gnss.jsonl', '/status.jsonl', '/pose.jsonl', '/pursuit.csv')):
            rows.append(f'- `{name}` · `{digest}`')
    return '\n'.join(rows) + '\n'


def recorded_handoffs(pose, status, start, end, zone):
    """Compare the producer's selected headings with the first confirmed recovery."""
    times = [stamp for stamp, _ in status]
    outputs = [p.get('rpi_arbitrator', {}).get('actual_serial_output') for _, p in status]
    output = [
        '', '## Recorded position-heading handoffs', '',
        'The pose record supplies the source. The bridge status supplies actual AUTO or PAUSE.',
        'Differences are signed estimate minus recovered F9P, measured at the last selected '
        'position-bearing sample. The sample age tells how far it precedes recovery.',
        '',
        '| Handoff | Heading jump | Bridge during outage | Recovered F9P | Estimate age at recovery | IMU difference | Position-derived difference |',
        '|---|---:|---|---:|---:|---:|---:|',
    ]
    prior = active = None
    count = 0

    def clock(stamp):
        return datetime.fromtimestamp(stamp, zone).isoformat(timespec='milliseconds')

    def emit(event, recovered=None):
        stamp, last = event['last']
        bridge = '/'.join(sorted(event['mode'])) or 'unavailable'
        row = f'| {clock(event["start"])} | {event["jump"]} | {bridge} |'
        if recovered is None:
            return row + ' No recovery | — | — | — |'
        recovered_stamp, f9p = recovered
        imu = last.get('imu_heading_deg')
        delta = '—' if imu is None else f'{angle_error(imu, f9p):+.2f}°'
        return (row + f' {f9p:.2f}° | {recovered_stamp - stamp:.3f} s | {delta} | '
                f'{angle_error(last["heading_deg"], f9p):+.2f}° |')

    for stamp, p in pose:
        nav = p.get('navigation')
        if nav is None or not start <= stamp <= end:
            continue
        if nav.get('heading_source') == 'LAT_LON_DERIVED' and nav.get('supported') is True:
            if active is None:
                jump = ('—' if prior is None or prior.get('heading_deg') is None else
                        f'{angle_error(nav["heading_deg"], prior["heading_deg"]):+.2f}°')
                active = dict(start=stamp, jump=jump, mode=set())
                count += 1
            active['last'] = stamp, nav
        if active is not None:
            actual = preceding(times, outputs, stamp, .25)
            if actual is not None:
                active['mode'].add(actual)
            if nav.get('heading_confirmed') is True:
                output.append(emit(active, (stamp, nav['heading_deg'])))
                active = None
        prior = nav
    if active is not None:
        output.append(emit(active))
    if not count:
        output[-2:] = ['No position-derived heading selections were recorded.']
    return '\n'.join(output) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence_root', type=Path)
    parser.add_argument('--end', default='2026-12-13T15:35:35-05:00')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root, output = args.evidence_root.resolve(), args.output.resolve()
    if output.is_relative_to(root):
        parser.error('Write derived results outside the captured evidence')
    end_time = datetime.fromisoformat(args.end)
    if end_time.utcoffset() is None:
        parser.error('Include a UTC offset in --end')
    end = end_time.timestamp()
    manifest = source_manifest(root)
    mission, = root.glob('mission_*/pursuit.csv')
    with mission.open('rb') as stream:
        if hashlib.file_digest(stream, 'sha256').hexdigest() != manifest[mission.relative_to(root).as_posix()]:
            raise ValueError('Mission pursuit file does not match the daily manifest')
    with mission.open(encoding='utf-8') as stream:
        next(stream)  # CSV header
        next(stream)  # Column descriptions
        launch = float(next(stream).split(',', 1)[0])
    inputs = [sorted(((t, p) for t, p in read_channel(root, channel, manifest)
                      if launch <= t <= end), key=itemgetter(0)) for channel in ('gnss', 'status')]
    start, counts, errors, last_comparable, final_loss = compare(*inputs, end)
    output.parent.mkdir(parents=True, exist_ok=True)
    results = report(root, start, end, counts, errors,
                     last_comparable, final_loss, end_time.tzinfo, manifest)
    results += recorded_handoffs(read_channel(root, 'pose', manifest), inputs[1],
                                 start, end, end_time.tzinfo)
    output.write_text(results, encoding='utf-8', newline='\n')


if __name__ == '__main__':
    main()
