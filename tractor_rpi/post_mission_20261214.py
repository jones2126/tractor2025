"""Post-mission collection UI using two fixed, locally installed systemd actions."""

from pathlib import Path
import re
import shutil
import stat
import subprocess
import threading


ARCHIVE_DIRECTORY = Path('/home/al')
UNITS = {'build': 'tractor-post-mission-archive.service',
         'resume': 'tractor-post-mission-resume.service'}
ARCHIVE_NAME = re.compile(r'field_day_\d{8}_\d{8}T\d{6}_\d{6}Z\.tgz')


class PostMission:
    def __init__(self, missions):
        self.missions = missions
        self.busy = False
        self.message = 'End Mission and park before building the archive.'
        self.archive = None

    def snapshot(self):
        with self.missions.lock:
            return dict(busy=self.busy, message=self.message, archive=self.archive,
                        active=self.missions.active_preview is not None)

    def start(self, action):
        unit = UNITS[action]
        with self.missions.lock:
            if self.busy or self.missions.active_preview is not None or self.missions.preflight == 'RUNNING':
                raise RuntimeError('End Mission and wait for collection or preflight to finish.')
            self.busy = True
            self.missions.preflight = 'NOT RUN'
            self.message = ('Sealing telemetry and verifying the archive…' if action == 'build'
                            else 'Restarting recording and the local handheld service…')
        threading.Thread(target=self.run, args=(action, unit), daemon=True).start()

    def run(self, action, unit):
        message = 'Action stopped before completion. Check the service journal.'
        try:
            before = set(ARCHIVE_DIRECTORY.glob('field_day_*.tgz.sha256'))
            subprocess.run(['/usr/bin/sudo', '-n', '/usr/bin/systemctl', 'start', unit],
                           check=True, capture_output=True, text=True)
            if action == 'build':
                sidecars = set(ARCHIVE_DIRECTORY.glob('field_day_*.tgz.sha256')) - before
                if len(sidecars) != 1:
                    raise ValueError('Expected one newly verified archive checksum.')
                sidecar = sidecars.pop()
                archive = sidecar.name.removesuffix('.sha256')
                self.archive_paths(archive)
                message = 'Archive verified on Tractor01. Download both files and verify the checksum off the Pi.'
                with self.missions.lock:
                    self.archive = archive
            else:
                message = 'Services started. Open or refresh local control on GL Wi-Fi and verify fresh Pause.'
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            detail = getattr(exc, 'stderr', '') or str(exc)
            message = f'Action failed. {detail.strip()} Inspect journalctl -u {unit}.'
        finally:
            with self.missions.lock:
                self.busy = False
                self.message = message

    @staticmethod
    def archive_paths(name):
        if not name or not ARCHIVE_NAME.fullmatch(name):
            raise ValueError('Build an archive first.')
        archive = ARCHIVE_DIRECTORY / name
        checksum = archive.with_name(name + '.sha256')
        for path in (archive, checksum):
            if not stat.S_ISREG(path.lstat().st_mode):
                raise ValueError('Archive and checksum must be regular files.')
        return archive, checksum

    def download(self, handler, *, checksum):
        with self.missions.lock:
            path = self.archive_paths(self.archive)[int(checksum)]
        with path.open('rb') as stream:
            handler.send_response(200)
            handler.send_header('Content-Type', 'application/octet-stream')
            handler.send_header('Content-Disposition', f'attachment; filename="{path.name}"')
            handler.send_header('Content-Length', str(path.stat().st_size))
            handler.send_header('Cache-Control', 'no-store')
            handler.end_headers()
            try:
                shutil.copyfileobj(stream, handler.wfile, 1024 * 1024)
            except (BrokenPipeError, ConnectionResetError):
                pass


POST_MISSION_HTML = '''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Tractor01 Post Mission</title>
<style>body{background:#121a23;color:#eef4fa;font:16px system-ui;margin:24px}
main{max-width:760px;margin:auto}button,a{padding:.55em;color:inherit}
button{background:#26384a;border:1px solid #789;border-radius:4px}button:disabled{opacity:.55}
label,.actions{display:block;margin:1em 0}.actions[hidden]{display:none}#status{white-space:pre-wrap}</style>
<main><h1>Tractor01 Post Mission</h1>
<p>End Mission and park before sealing the logs. Building the archive stops handheld control and telemetry recording.</p>
<label><input type="checkbox" id="parked"> Stationary, engine off, blades off, handheld Pause</label>
<div class="actions"><button id="build">Build Archive</button> <button id="resume">Resume Handheld Service</button></div>
<div class="actions" id="transfer" hidden><a id="archive">Download Archive</a>
<a id="checksum">Download SHA-256</a></div>
<p id="status" role="status"></p></main>
<script>
const get=id=>document.getElementById(id),key=new URLSearchParams(location.search).get('key');
const headers={'X-Operator-Key':key,'Content-Type':'application/json'};
let state={busy:true};
function paint(){
  for(const action of ['build','resume'])get(action).disabled=state.busy||state.active||!get('parked').checked;
  get('transfer').hidden=!state.archive;
}
for(const file of ['archive','checksum'])get(file).href='/api/post-mission/'+file+'?key='+encodeURIComponent(key);
async function refresh(){
  try{const r=await fetch('/api/post-mission',{headers}), data=await r.json();
      if(!r.ok)throw Error(data.error);state=data;get('status').textContent=state.message;paint();}
  catch(e){get('status').textContent=e.message;}
}
async function action(name){
  state.busy=true;paint();
  try{const r=await fetch('/api/post-mission/'+name,{method:'POST',headers,
        body:JSON.stringify({parked:get('parked').checked})});
      if(!r.ok)throw Error((await r.json()).error);
      get('parked').checked=false;await refresh();}
  catch(e){get('status').textContent=e.message;state.busy=false;paint();}
}
get('parked').onchange=paint;
for(const name of ['build','resume'])get(name).onclick=()=>action(name);
paint();refresh();setInterval(refresh,1500);
</script></html>'''
