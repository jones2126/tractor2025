"""2026-12-13: join the North mission, bridge telemetry and handheld mode events."""

import argparse
import bisect
import collections
import csv
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
from zoneinfo import ZoneInfo


TOOLS = Path(__file__).resolve().parent
SITE = TOOLS.parent / 'sites/62_Collins_multi_boundary_20260915'
EASTERN = ZoneInfo('America/New_York')
AUTO = 'AUTO_MPS'
BOUNDARY = {'A · Entrance': 'Entrance', 'Ring B': 'Ring B (first ring)', 'Ring C': 'Ring C (second ring)'}


def timestamp(value):
    return dt.datetime.fromisoformat(value).timestamp()


def local(value):
    return dt.datetime.fromtimestamp(value, EASTERN).strftime('%H:%M:%S.%f')[:-3]


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def journal(paths):
    for path in sorted(paths):
        with path.open(encoding='utf-8') as file:
            for line in file:
                yield json.loads(line)


class Series:
    def __init__(self, rows):
        self.rows = sorted(rows, key=lambda row: row[0])
        self.times = [t for t, _ in self.rows]

    def last(self, t, max_age=.5):
        index = bisect.bisect_right(self.times, t) - 1
        if index >= 0 and t - self.times[index] <= max_age:
            return self.rows[index][1]
        return {}

    def window(self, start, end):
        return self.rows[bisect.bisect_left(self.times, start):bisect.bisect_left(self.times, end)]


def verified_file_count(root):
    checks = next(root.glob('shutdown_evidence_*/DAILY_SHA256SUMS'))
    lines = checks.read_text(encoding='utf-8').splitlines()
    for line in lines:
        expected, name = line.split('  ', 1)
        with (root / name).open('rb') as source:
            if hashlib.file_digest(source, 'sha256').hexdigest() != expected:
                raise ValueError(f'Checksum mismatch: {name}')
    return len(lines)


def route_sections():
    replay = (SITE/'analysis/20261210_backyard_mission_North.html').read_text(encoding='utf-8')
    model, _ = json.JSONDecoder().raw_decode(replay.split('const model = ', 1)[1])
    start = 0
    sections = []
    for leg in model['runs'][0]['legs']:
        sections.append((start, BOUNDARY.get(leg['id'], leg['id'])))
        start += sum(math.dist(a, b) for a, b in zip(leg['points'], leg['points'][1:]))
    sections.append((start, 'Stripes'))
    return sections


def diagnose(pursuit, t):
    for _, row in pursuit.window(t - .8, t + .05):
        reason = row.get('wait_reason', '').split('; select', 1)[0]
        if reason.startswith('fix_quality='):
            return 'Position fix dropped', reason
        if reason.startswith('heading carrier='):
            return 'Heading carrier lost Fixed', reason
        if reason.startswith('headValid=False'):
            return 'Heading validity lost', reason
        if reason.startswith('heading accuracy='):
            return 'Heading accuracy limit', reason
        if reason.startswith('heading baseline'):
            return 'Heading baseline limit', reason
    return 'See controller log', pursuit.last(t).get('wait_reason', '')


def main(root, output):
    checked = verified_file_count(root)
    mission, = root.glob('mission_*/pursuit.csv')
    manifest = json.loads((mission.parent/'manifest.json').read_text(encoding='utf-8'))
    route_file = mission.parent / manifest['mission']
    route = [tuple(map(float, line.split()[:2])) for line in route_file.read_text().splitlines()]
    origin = route[0]
    lon_scale = 111320 * math.cos(math.radians(origin[0]))

    def xy(lat, lon):
        return [round((lon-origin[1])*lon_scale, 3), round((lat-origin[0])*110540, 3)]

    with mission.open(encoding='utf-8', newline='') as file:
        reader = csv.DictReader(file)
        pursuit = Series((float(row['timestamp']), row) for row in reader if number(row['timestamp']) is not None)
    start, end = pursuit.times[0], pursuit.times[-1]
    sections = route_sections()
    section_starts = [s for s, _ in sections]
    series = {}
    for channel in ('status', 'gnss'):
        series[channel] = Series((t, row['payload'])
                                 for row in journal(root.glob(f'telemetry_*/{channel}.jsonl'))
                                 if start - 1 <= (t := timestamp(row['utc'])) <= end + 1)
    status, gnss = series['status'], series['gnss']
    phone = [(t, row) for row in journal(root.rglob('wifi_primary_control_20261213*.jsonl'))
             if start <= (t := timestamp(row['time'])) <= end]
    transitions = [(t, row) for t, row in phone if row['event'] == 'mode_transition']
    bridge_stops = []
    previous_mode = None
    for t, row in status.rows:
        arb = row.get('rpi_arbitrator', {})
        actual = arb.get('actual_serial_output')
        if actual == 'PAUSE' and previous_mode in (AUTO, 'MANUAL_PERCENT'):
            bridge_stops.append((t, previous_mode, arb))
        previous_mode = actual

    def event(t, kind, label, notes, related=None, reason=None):
        arb = status.last(t).get('rpi_arbitrator', {})
        gps = gnss.last(t)
        lat, lon = number(gps.get('lat')), number(gps.get('lon'))
        progress = number(arb.get('route_progress_m'))
        section = sections[bisect.bisect_right(section_starts, progress)-1][1] if progress is not None else None
        pp = pursuit.last(t)
        return dict(t=round(t-start, 3), time=local(t), kind=kind, label=label, notes=notes,
                    s=progress, section=section, lat=lat, lon=lon,
                    xy=xy(lat, lon) if lat is not None and lon is not None else None,
                    route_cte_m=number(pp.get('route_cross_track_err_m')),
                    lookahead_error_m=number(pp.get('cross_track_err_m')),
                    waypoint_idx=number(pp.get('waypoint_idx')), phone_fresh=arb.get('phone_link_fresh'),
                    requested=arb.get('requested_mode'), actual=arb.get('actual_serial_output'),
                    position_fix=gps.get('fix_quality'), heading_carrier=gps.get('carrier'),
                    heading_valid=gps.get('headValid'), related=related, bridge_reason=reason)

    events = []
    for t, mode, arb in bridge_stops:
        reason = arb.get('exact_reason', '')
        if reason == 'operator requested Pause':
            continue  # Individual handheld actions are represented by their source records.
        if mode == AUTO:
            label, note = diagnose(pursuit, t)
            ack = next((local(u) for u, row in transitions if u >= t and row['from_mode'] == 'auto'
                        and row['to_mode'] == 'pause'), None)
            item = event(t, 'Safety stop', label, note, related=ack, reason=reason)
            item['preceding_fix_samples'] = dict(collections.Counter(
                p['fix_quality'] for _, p in gnss.window(t-.8, t+.05)))
            events.append(item)
        else:
            events.append(event(t, 'Manual safety stop', 'Manual stopped by bridge', reason, reason=reason))

    attempts = []
    for index, (t, row) in enumerate(transitions):
        from_mode, to_mode = row['from_mode'], row['to_mode']
        why = row.get('reason', '')
        if to_mode == 'auto':
            until = transitions[index+1][0] if index+1 < len(transitions) else end
            granted = any(p.get('rpi_arbitrator', {}).get('actual_serial_output') == AUTO
                          for _, p in status.window(t, until))
            attempts.append(dict(start=t, end=until, granted=granted))
            events.append(event(t, 'AUTO request', 'AUTO granted' if granted else 'AUTO stayed in PAUSE', why))
        elif to_mode == 'manual':
            events.append(event(t, 'Manual', f'{from_mode.upper()} to MANUAL', why))
        elif to_mode == 'pause':
            if why != 'guarded_pause':
                events.append(event(t, 'Phone event', f'Phone entered PAUSE ({why})', why))
                continue
            preceding = attempts[-1] if attempts and from_mode == 'auto' else None
            bridge = [stop for stop in bridge_stops if preceding and preceding['start'] <= stop[0] < t
                      and stop[1] == AUTO]
            if bridge:
                result = 'Acknowledged prior safety stop'
                related = local(bridge[-1][0])
            elif preceding and not preceding['granted']:
                result, related = 'Returned to PAUSE after blocked AUTO request', None
            else:
                result, related = f'Operator selected PAUSE from {from_mode.upper()}', None
            events.append(event(t, 'Handheld PAUSE', result, why, related=related))
    for t, row in phone:
        if row['event'] == 'phone_freshness_expired':
            events.append(event(t, 'Phone event', 'Handheld link freshness expired', 'See bridge and controller events for motion outcome.'))
    events.sort(key=lambda item: item['t'])

    trace = []
    previous_pick = -math.inf
    for t, p in gnss.rows:
        if t < start or t - previous_pick < .2 or p.get('lat') is None or p.get('lon') is None:
            continue
        previous_pick = t
        arb = status.last(t).get('rpi_arbitrator', {})
        trace.append([round(t-start, 3), *xy(p['lat'], p['lon']), arb.get('actual_serial_output'),
                      arb.get('route_progress_m'), p.get('fix_quality'), p.get('carrier'), p.get('headValid')])
    gaps = [round(b-a, 3) for a, b in zip(status.times, status.times[1:]) if b-a > .25]
    mode_duration = collections.Counter()
    for (a, row), (b, _) in zip(status.rows, status.rows[1:]):
        if start <= a <= end and b-a <= .25:
            mode_duration[row['rpi_arbitrator']['actual_serial_output']] += b-a
    progress = max(row['rpi_arbitrator'].get('route_progress_m', 0) for _, row in status.rows)
    safeties = [e for e in events if e['kind'] == 'Safety stop']
    summary = dict(files_verified=checked, pursuit_sessions=1, pursuit_rows=len(pursuit.rows),
                   start=local(start), end=local(end), duration=round(end-start),
                   safety_stops=len(safeties), safety_triggers=dict(collections.Counter(e['label'] for e in safeties)),
                   handheld_pauses=dict(collections.Counter(e['label'] for e in events if e['kind'] == 'Handheld PAUSE')),
                   auto_requests=len(attempts), auto_granted=sum(a['granted'] for a in attempts),
                   mode_seconds={k: round(v, 1) for k, v in mode_duration.items()},
                   status_gaps_over_250ms=gaps, max_progress_m=progress,
                   max_progress_section=sections[bisect.bisect_right(section_starts, progress)-1][1],
                   longest_safety_ack_s=max((round(u-(start+e['t']), 2) for e in safeties for u, row in transitions
                                            if e['related'] == local(u)), default=None))
    output.mkdir(parents=True, exist_ok=True)
    with (output/'north_pause_timeline_20261213.csv').open('w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=[key for key in events[0] if key not in ('xy', 'preceding_fix_samples')]
                                + ['preceding_fix_samples'],
                                extrasaction='ignore')
        writer.writeheader()
        writer.writerows(events)
    data = dict(route=[xy(*p) for p in route], trace=trace, events=events, summary=summary)
    template = (TOOLS/'north-pause-replay-template-20261213.html').read_text(encoding='utf-8')
    (output/'north_pause_replay_20261213.html').write_text(
        template.replace('__REPLAY_DATA__', json.dumps(data, separators=(',', ':')).replace('<', '\\u003c')),
        encoding='utf-8')
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('daily_directory', type=Path)
    parser.add_argument('output_directory', type=Path)
    args = parser.parse_args()
    main(args.daily_directory, args.output_directory)
