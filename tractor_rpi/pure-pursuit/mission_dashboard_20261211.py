#!/usr/bin/env python3
"""2026-12-11 Tractor01 dashboard for reviewed missions in missions/active."""

import argparse
import importlib.util
import json
import math
import os
import secrets
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from zoneinfo import ZoneInfo

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from tractor_rpi.post_mission_20261214 import PostMission, POST_MISSION_HTML
from tractor_rpi.position_model import ASSISTED_LIMIT_S, ASSISTED_SPEED_MPS, read_navigation

ACTIVE = 'missions/active/'
RUNTIME = Path('/run/tractor-mission-dashboard')
SYNC_STATUS = Path('/run/tractor-repo-sync/status')
FIELD_LOGS = Path('/home/al/field_logs')
FIRMWARE = 'teensy_main_20261110_rpi_command_lease_v5'
ASSISTED_MISSION = '20261211_backyard_mission_North_UNTESTED.txt'
ENCODER_CALIBRATION = (ROOT / 'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans'
                       / '20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/encoder_calibration.json')
SOURCE = (ROOT / 'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans'
          / '20261104_PHONE_ARBITRATOR_OUTER_PERIMETER_DRAFT_UNTESTED/mission_dashboard_production_20261109.py')
spec = importlib.util.spec_from_file_location('tractor_dashboard_view', SOURCE)
production = importlib.util.module_from_spec(spec)
spec.loader.exec_module(production)
dashboard = production.dashboard


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT, timeout=10,
                                   stderr=subprocess.DEVNULL)


def sync_status():
    try:
        result, local, remote, detail = SYNC_STATUS.read_text(encoding='utf-8').splitlines()
    except (OSError, ValueError):
        return dict(ok=False, detail='Current-boot GitHub sync is not verified.')
    return dict(ok=result == 'ok' and local == remote and len(local) == 40,
                local=local, remote=remote, detail=detail)


def synced_commit():
    status = sync_status()
    if not status['ok'] or git('rev-parse', 'HEAD').decode().strip() != status['local']:
        raise RuntimeError('GitHub sync is not verified for the current checkout. Open Startup.')
    return status['local']


def mission_names(commit):
    names = []
    for entry in git('ls-tree', '-rz', commit, '--', ACTIVE).decode().split('\0'):
        if not entry:
            continue
        metadata, path = entry.split('\t', 1)
        name = path.removeprefix(ACTIVE)
        if metadata.split()[0] in ('100644', '100755') and '/' not in name and name.endswith('.txt'):
            names.append(name)
    return names


def route_payload(source):
    rows = []
    for number, line in enumerate(source.decode('ascii').splitlines(), 1):
        try:
            lat, lon, heading, lookahead, speed = map(float, line.split())
            if (not all(map(math.isfinite, (lat, lon, heading, lookahead, speed)))
                    or not -90 < lat < 90 or not -180 <= lon <= 180
                    or lookahead <= 0 or speed < 0):
                raise ValueError
        except ValueError as exc:
            raise ValueError(f'Invalid mission row {number}. Expected lat, lon, heading, lookahead, speed.') from exc
        rows.append((lat, lon, heading, lookahead, speed))
    if len(rows) < 2 or not any(row[:2] != rows[0][:2] for row in rows[1:]):
        raise ValueError('Mission needs at least two distinct coordinates.')
    lat0, lon0, heading0, *_ = rows[0]
    lon_scale = 111_320.0 * math.cos(math.radians(lat0))
    return dict(path=[dict(x=(lon-lon0)*lon_scale, y=(lat-lat0)*110_540.0,
                           speed=speed, lookahead=lookahead)
                      for lat, lon, _, lookahead, speed in rows],
                phases=[], waypoints=len(rows), origin_lat=lat0, origin_lon=lon0,
                lon_scale=lon_scale, lat_scale=110_540.0,
                start_heading_deg=(90.0-math.degrees(heading0)) % 360.0)


def write_runtime(name, value):
    temporary = RUNTIME / ('.' + name)
    descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(descriptor, 'w', encoding='utf-8') as output:
            output.write(value + '\n')
        temporary.replace(RUNTIME / name)
    finally:
        temporary.unlink(missing_ok=True)


def require_north_assistance(arb):
    from tractor_rpi.calc_publish_position import load_scales
    _, calibration_id = load_scales(ENCODER_CALIBRATION)
    nav = read_navigation(time.monotonic())
    if (not arb.get('north_assistance_configured') or not nav
            or any(nav.get(flag) is not True for flag in
                   ('supported', 'position_confirmed', 'heading_confirmed',
                    'position_assistance_enabled', 'position_assistance_ready'))
            or nav.get('encoder_calibration_id') != calibration_id
            or nav.get('assisted_limit_s') != ASSISTED_LIMIT_S
            or nav.get('speed_mps') != ASSISTED_SPEED_MPS
            or nav.get('heading_alignment') != 'SOURCE_TIME_GYRO_ALIGNED'):
        raise RuntimeError('North requires confirmed GNSS, IMU heading and calibrated wheel assistance. Check Startup and the North service settings.')


class ActiveMissions:
    def __init__(self, state):
        self.state = state
        self.lock = threading.Lock()
        self.previews = {}
        self.active_preview = None
        self.preflight = 'NOT RUN'
        self.preflight_commit = None
        self.preflight_output = ''
        self.post_mission = PostMission(self)

    def startup(self):
        with self.lock:
            return dict(sync=sync_status(), preflight=self.preflight, output=self.preflight_output)

    def preview(self, name):
        with self.lock:
            if self.active_preview is not None:
                return self.active_preview
            commit = synced_commit()
            if name not in mission_names(commit):
                raise ValueError('Select a reviewed .txt from missions/active/.')
            prior = self.previews.get(name)
            if prior and prior[0] == commit:
                return prior[2]
            source = git('show', f'{commit}:{ACTIVE}{name}')
            payload = route_payload(source)
            payload.update(name=name, preview=secrets.token_hex(16), assisted=name == ASSISTED_MISSION)
            self.previews[name] = (commit, source, payload)
            return payload

    def run_preflight(self):
        with self.lock:
            if self.active_preview is not None or self.preflight == 'RUNNING' or self.post_mission.busy:
                raise RuntimeError('Finish the active mission or preflight first.')
            self.preflight = 'RUNNING'
            self.preflight_output = ''
            sync = sync_status()
            self.preflight_commit = sync.get('local') if sync['ok'] else None
        threading.Thread(target=self.finish_preflight, daemon=True).start()

    def finish_preflight(self):
        command = [sys.executable, '-u', '-m', 'tractor_rpi.tractor_preflight',
                   '--expected-firmware', FIRMWARE, '--confirm-engine-off', '--heading-wait-seconds', '120']
        passed = False
        try:
            result = subprocess.run(command, cwd=ROOT, text=True, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, timeout=240)
            output = result.stdout
            passed = result.returncode == 0
        except (OSError, subprocess.SubprocessError) as exc:
            output = str(exc)
        with self.lock:
            self.preflight = 'PASS' if passed else 'FAIL'
            self.preflight_output = output

    def start(self, name, preview):
        with self.lock:
            if self.active_preview is not None or self.post_mission.busy:
                raise RuntimeError('A mission is already active.')
            commit = synced_commit()
            if self.preflight != 'PASS' or self.preflight_commit != commit:
                raise RuntimeError('Run and pass preflight from Startup for the synced checkout.')
            selected = self.previews.get(name)
            if not selected or selected[0] != commit or selected[2]['preview'] != preview:
                raise RuntimeError('Preview the mission again before starting.')
            ok, reason = dashboard.safe_to_start(self.state)
            if not ok:
                raise RuntimeError(reason)
            arb = self.state.snapshot()['bridge'].get('rpi_arbitrator', {})
            if arb.get('mission_authority') != 'dashboard_run':
                raise RuntimeError('The dashboard-run safety arbitrator is not ready.')
            assisted = name == ASSISTED_MISSION
            if assisted:
                require_north_assistance(arb)
            now = datetime.now(ZoneInfo('America/New_York'))
            directory = FIELD_LOGS / now.date().isoformat() / now.strftime('mission_%H%M%S_%f')
            directory.mkdir(parents=True)
            route = directory / name
            route.write_bytes(selected[1])
            (directory / 'manifest.json').write_text(
                json.dumps(dict(mission=name, commit=commit, navigation='imu_heading_encoder_position'
                                if assisted else 'standard_gnss'), indent=2) + '\n', encoding='utf-8')
            run_id = secrets.token_hex(16)
            args = [sys.executable, '-u', str(HERE / 'pure_pursuit_arbitrator_feed_20261031.py'), str(route),
                    '--mode', 'live', '--gps-port', '6010', '--arbitrator-proposal-only', '--port', '16004',
                    '--max-speed', '1.0', '--tracking-window', '6', '--reacquire-max-advance', '2',
                    '--resume-stable-seconds', '5', '--control-port', '6011', '--telemetry-port', '6012',
                    '--pursuit-log', str(directory / 'pursuit.csv')]
            if assisted:
                args.append('--phase1-supported-pose')
            with self.state.lock:
                self.state.controller = {}
                self.state.controller_time = 0.0
                self.state.output.clear()
                self.state.output.append(f'Starting {name} from {commit[:12]}')
                process = subprocess.Popen(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                           text=True, bufsize=1, start_new_session=True,
                                           env={**os.environ, 'TRACTOR_MISSION_RUN_ID': run_id})
                try:
                    if assisted:
                        write_runtime('active-assisted-run', run_id)
                    write_runtime('active-run', run_id)
                except OSError:
                    (RUNTIME / 'active-assisted-run').unlink(missing_ok=True)
                    process.terminate()
                    process.wait(timeout=5)
                    process.stdout.close()
                    raise
                self.active_preview = selected[2]
                self.state.process = process
                self.state.process_state = 'STARTING'
            threading.Thread(target=dashboard.process_output,
                             args=(self.state, process, directory / 'controller.txt'), daemon=True).start()
            threading.Thread(target=self.finish_mission, args=(process,), daemon=True).start()

    def finish_mission(self, process):
        process.wait()
        with self.lock:
            (RUNTIME / 'active-run').unlink(missing_ok=True)
            (RUNTIME / 'active-assisted-run').unlink(missing_ok=True)
            dashboard.process_waiter(self.state, process)
            self.active_preview = None

    def stop(self):
        with self.lock, self.state.lock:
            if self.state.process is None:
                return
            (RUNTIME / 'active-run').unlink(missing_ok=True)
            (RUNTIME / 'active-assisted-run').unlink(missing_ok=True)
            os.killpg(self.state.process.pid, signal.SIGINT)


STARTUP_HTML = '''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Tractor01 Startup</title>
<style>body{color-scheme:dark;background:#101418;color:#e8edf2;font:16px system-ui;margin:24px}
pre{white-space:pre-wrap}button{padding:10px}section{max-width:90ch}textarea{width:100%;min-height:10em}</style>
<main><h1>Tractor01 Startup</h1><section><h2>GitHub sync</h2><pre id="sync"></pre>
<h2>Preflight</h2><label><input id="parked" type="checkbox"> Parked, engine off, blades off, handheld Pause</label>
<button id="run">Run Preflight</button> <button id="copy">Copy Output</button>
<span id="copyStatus" role="status"></span>
<textarea id="copyText" aria-label="Startup output to copy" readonly hidden></textarea>
<pre id="preflight" aria-live="polite"></pre><pre id="output"></pre>
</section></main><script>
const headers={'X-Operator-Key':new URLSearchParams(location.search).get('key')||'', 'Content-Type':'application/json'};
const get=id=>document.getElementById(id); let state='';
async function refresh(){try{const r=await fetch('/api/startup',{headers});const x=await r.json();
if(!r.ok)throw Error(x.error); get('sync').textContent=x.sync.detail+'\\nLocal: '+(x.sync.local||'unknown')+'\\nGitHub: '+(x.sync.remote||'unknown');
state=x.preflight;get('preflight').textContent=state;get('output').textContent=x.output;}catch(e){get('sync').textContent=e.message;}
get('run').disabled=state==='RUNNING'||!get('parked').checked;}
get('parked').onchange=refresh;get('run').onclick=async()=>{get('run').disabled=true;
try{const r=await fetch('/api/preflight',{method:'POST',headers,body:JSON.stringify({parked:get('parked').checked})});
if(!r.ok)throw Error((await r.json()).error);get('parked').checked=false;await refresh();}catch(e){alert(e.message);}};
// 2026-12-13: support clipboard copying on the dashboard's HTTP address.
get('copy').onclick=()=>{
  const field=get('copyText');
  field.value=['Tractor01 Startup', 'GitHub sync', get('sync').textContent,
    'Preflight: '+get('preflight').textContent, get('output').textContent].join('\\n');
  field.hidden=false;
  field.select();
  let copied=false;
  try{copied=document.execCommand('copy');}catch(e){}
  if(copied){field.hidden=true;get('copy').focus();}
  get('copyStatus').textContent=copied?'Startup output copied.':'Press Ctrl+C to copy the selected output.';
};
refresh();setInterval(refresh,1000);</script></html>'''


def install_view():
    view = dashboard.HTML.replace('Tractor01 - production phone-controlled outer perimeter', 'Tractor01 missions')
    view = view.replace('Starts at the recorded base point. Blades off. Follow voice guidance to the start; automatic recovery may advance at most 5 m.',
                        'Select a mission and review its route. Run preflight from Startup.')
    view = view.replace('<button id="messages"', '<label for="missionSelect">Mission</label><select id="missionSelect"></select>'
                        '<button id="startup" class="button messages">OPEN STARTUP</button>'
                        '<button id="postMission" class="button messages">OPEN POST MISSION</button>'
                        '<button id="end" class="button pause" disabled>END MISSION</button><button id="messages"')
    first = view.index('async function command(name)')
    last = view.index('startBtn.onclick=', first)
    view = view[:first] + '''async function command(name){try{
    if(name==='start'&&(!DATA||!confirm('Start '+DATA.name+(DATA.assisted?' with IMU heading and encoder position assistance':'')+'? Confirm blades off, handheld Pause and transmission disengaged.')))return;
    await api('/api/'+name,'POST',name==='start'?{name:DATA.name,preview:DATA.preview}:{});
    }catch(e){alert(e.message)}}
    ''' + view[last:]
    view = view.replace('startBtn.disabled=active;', '''startBtn.disabled=active||!s.start_ready;
    document.getElementById('missionSelect').disabled=active;
    document.getElementById('end').disabled=!active;''')
    view = view.replace("async function poll(){try{const s=await api('/api/state');draw(s)}",
                        "async function poll(){try{const s=await api('/api/state');if(DATA)draw(s)}")
    first = view.index("(async()=>{try{DATA=await api('/api/mission')")
    last = view.index('</script>', first)
    view = view[:first] + '''const missionSelect=document.getElementById('missionSelect');
    document.getElementById('startup').onclick=()=>window.open('/startup?key='+encodeURIComponent(key),'_blank');
    document.getElementById('postMission').onclick=()=>window.open('/post-mission?key='+encodeURIComponent(key),'_blank');
    document.getElementById('end').onclick=()=>command('end');
    async function previewMission(){const name=missionSelect.value;DATA=null;startBtn.disabled=true;
      svg.replaceChildren();trailPoints=[];
      try {const preview=await api('/api/mission?name='+encodeURIComponent(name));
        if(missionSelect.value===name){DATA=preview;missionSelect.value=preview.name;setupMap();}}
      catch(e){out.textContent=e.message;}}
    missionSelect.onchange=previewMission;
    (async()=>{startBtn.disabled=true;
      try{const catalog=await api('/api/missions');missionSelect.replaceChildren(...catalog.names.map(n=>new Option(n,n)));
        if(catalog.active)missionSelect.value=catalog.active;
        if(missionSelect.value)await previewMission();else out.textContent='No synced active missions. Open Startup.';
      }catch(e){out.textContent=e.message;}poll();})();
    ''' + view[last:]
    dashboard.HTML = view


def handler(missions, token):
    class Handler(dashboard.handler_factory(missions.state, token, None)):
        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ('/startup', '/post-mission'):
                if not self.authorized():
                    return self.send_json({'error': 'Invalid operator key'}, 403)
                body = (STARTUP_HTML if url.path == '/startup' else POST_MISSION_HTML).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)
                return
            if url.path not in ('/api/startup', '/api/missions', '/api/mission', '/api/state',
                                '/api/post-mission', '/api/post-mission/archive', '/api/post-mission/checksum'):
                return super().do_GET()
            if not self.authorized():
                return self.send_json({'error': 'Invalid operator key'}, 403)
            try:
                if url.path == '/api/startup':
                    return self.send_json(missions.startup())
                if url.path == '/api/post-mission':
                    return self.send_json(missions.post_mission.snapshot())
                if url.path.startswith('/api/post-mission/'):
                    return missions.post_mission.download(self, checksum=url.path.endswith('/checksum'))
                if url.path == '/api/missions':
                    with missions.lock:
                        active = missions.active_preview
                        commit = synced_commit() if active is None else missions.previews[active['name']][0]
                        names = mission_names(commit)
                    return self.send_json(dict(names=names, active=active and active['name']))
                if url.path == '/api/state':
                    state = missions.state.snapshot()
                    startup = missions.startup()
                    state['start_ready'] = startup['sync']['ok'] and startup['preflight'] == 'PASS'
                    return self.send_json(state)
                return self.send_json(missions.preview(parse_qs(url.query).get('name', [''])[0]))
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self.send_json({'error': str(exc)}, 409)

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ('/api/start', '/api/preflight', '/api/end',
                            '/api/post-mission/build', '/api/post-mission/resume'):
                return super().do_POST()
            if not self.authorized():
                return self.send_json({'error': 'Invalid operator key'}, 403)
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 <= size <= 4096:
                    raise ValueError('Invalid request size.')
                payload = json.loads(self.rfile.read(size) or '{}')
                if not isinstance(payload, dict):
                    raise ValueError('Expected a JSON object.')
                if path == '/api/preflight':
                    if payload.get('parked') is not True:
                        raise ValueError('Confirm parked with engine off, blades off, and handheld Pause.')
                    missions.run_preflight()
                elif path == '/api/end':
                    missions.stop()
                elif path.startswith('/api/post-mission/'):
                    if payload.get('parked') is not True:
                        raise ValueError('Confirm stationary, engine off, blades off, and handheld Pause.')
                    missions.post_mission.start(path.rsplit('/', 1)[1])
                else:
                    if not all(isinstance(payload.get(key), str) for key in ('name', 'preview')):
                        raise ValueError('Select and preview a mission first.')
                    missions.start(payload['name'], payload['preview'])
            except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
                return self.send_json({'error': str(exc)}, 409)
            return self.send_json({'ok': True})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8088)
    args = parser.parse_args()
    install_view()
    token = secrets.token_urlsafe(18)
    state = dashboard.MissionState()
    missions = ActiveMissions(state)
    with dashboard.ThreadingHTTPServer((args.host, args.port), handler(missions, token)) as server:
        # Claim the listening socket before touching another instance's runtime files.
        for name in ('active-run', 'active-assisted-run', 'dashboard-url.txt',
                     '.active-run', '.active-assisted-run', '.dashboard-url.txt'):
            (RUNTIME / name).unlink(missing_ok=True)
        for port, kind in ((6012, 'controller'), (6003, 'bridge'), (6013, 'gps')):
            threading.Thread(target=dashboard.udp_listener, args=(state, port, kind), daemon=True).start()
        # 2026-12-13: the field laptop reaches Tractor01 over ZeroTier.
        url = f'http://{dashboard.TRACTOR_ZEROTIER_IP}:{server.server_port}/?key={token}'
        write_runtime('dashboard-url.txt', url)
        threading.Thread(target=dashboard.notify_dashboard_url, args=(url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            missions.stop()
            (RUNTIME / 'dashboard-url.txt').unlink(missing_ok=True)


if __name__ == '__main__':
    main()
