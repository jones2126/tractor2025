"""2026-12-01: preserve ALL daily field evidence before operator shutdown.

Only after dashboard/controller closed, tractor parked, engine off and Pause.
Stops acquisition for a stable capture; retains all originals and incomplete
segments. Archive and sidecar must be independently verified off Pi.
"""
import argparse
import datetime as dt
from zoneinfo import ZoneInfo
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import time

from tractor_rpi.telemetry_ipc import request
from tractor_rpi.tools.export_telemetry_run import verify

ROOT=Path(__file__).resolve().parents[2]
SERVICES=('calc-publish-position.service','tractor-teensy-bridge.service',
          'tractor-phone-arbitrator.service','tractor-telemetry-recorder.service',
          'tractor-startup-preflight.service','pilog.service','pilog.timer')
PHONE_PREFIXES=('wifi_primary_control_','phone_flight_recorder_')
STOP_UNITS=('tractor-startup-preflight.service','pilog.timer','pilog.service',
            'tractor-phone-arbitrator.service','calc-publish-position.service',
            'tractor-telemetry-recorder.service')

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()

def relevant(path,day,midnight):
    return day.replace('-','') in path.name or path.stat().st_mtime>=midnight

def capture(args,output,timeout=30):
    try:
        r=subprocess.run(args,cwd=ROOT,capture_output=True,text=True,timeout=timeout)
        text=r.stdout+'\nSTDERR:\n'+r.stderr
        code=r.returncode
    except (OSError,subprocess.TimeoutExpired) as exc:
        text=str(exc);code=-1
    output.write_text('exit_status='+str(code)+'\n'+text,encoding='utf-8')
    return code

def verify_archive(target,day,sums):
    with tarfile.open(target,'r:gz') as archive:
        actual={}
        for member in archive:
            if not member.isfile():continue
            name=str(Path(member.name).relative_to(day))
            if name not in sums:continue
            h=hashlib.sha256()
            with archive.extractfile(member) as f:
                for block in iter(lambda:f.read(1048576),b''):h.update(block)
            actual[name]=h.hexdigest()
        if actual!=sums:raise RuntimeError('Archive verification mismatch; retain originals and investigate')

def no_controller():
    processes=subprocess.run(['pgrep','-f',r'[p]ure_pursuit_(arbitrator_feed|controller)_.*\.py'],capture_output=True,text=True)
    if processes.returncode!=1:raise RuntimeError('Close dashboard/controller and wait for its prompt before collecting')

def stopped_state(unit,state):
    # Timers have ActiveState but no MainPID property. Never mistake missing
    # MainPID for a running process on a non-service unit.
    return (state.get('ActiveState') in ('inactive','failed')
            and (unit.endswith('.timer') or state.get('MainPID')=='0'))

def assert_quiet():
    for unit in STOP_UNITS:
        result=subprocess.run(['systemctl','show',unit,'-p','ActiveState','-p','MainPID'],capture_output=True,text=True)
        state=dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
        if result.returncode or not stopped_state(unit,state):
            raise RuntimeError('Acquisition is not stopped: '+unit+' '+str(state)+'; evidence retained; no archive claimed')

def resume_status(daydir,boot_epoch):
    snapshots=sorted(daydir.glob('shutdown_evidence_*/safe_status_before_stop.json'))
    for path in reversed(snapshots):
        if path.stat().st_mtime<boot_epoch:continue
        p=json.loads(path.read_text());arb=p.get('rpi_arbitrator',{})
        if arb.get('requested_mode')=='PAUSE' and arb.get('actual_serial_output')=='PAUSE':return p,str(path)
    raise RuntimeError('No same-boot saved Pause snapshot to resume; no services restarted')

def current_boot_epoch():
    return time.time()-float(Path('/proc/uptime').read_text().split()[0])-2

def safety_gate():
    no_controller()
    rows=request(dict(op='window',channel='status',since=time.monotonic()-1))['records']
    if not rows:raise RuntimeError('No fresh status to confirm Pause; no services stopped')
    row=rows[-1];p=row['payload'];arb=p.get('rpi_arbitrator',{})
    if time.monotonic()-row['monotonic_s']>1:raise RuntimeError('Status stale; no services stopped')
    if arb.get('requested_mode')!='PAUSE' or arb.get('actual_serial_output')!='PAUSE':
        raise RuntimeError('Select handheld Pause and retry; no services stopped')
    return p

def main(argv=None,*,logroot=Path('/home/al/field_logs'),archive_home=Path('/home/al'),legacy_root=Path('/home/al/repos/field-testing-data')):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parked-engine-off-pause',action='store_true')
    parser.add_argument('--resume',action='store_true',help='Finish an interrupted collection with acquisition already stopped')
    parser.add_argument('--dashboard', action='store_true', help='Use the installed dashboard permissions for stopping acquisition')
    parser.add_argument('--date',default=dt.datetime.now(ZoneInfo('America/New_York')).date().isoformat())
    args=parser.parse_args(argv)
    if not args.parked_engine_off_pause:parser.error('Park, engine OFF, handheld Pause, close dashboard; supply --parked-engine-off-pause')
    if os.geteuid()!=0 and not args.dashboard:
        parser.error('Use sudo for command-line collection, or the installed Post Mission service')
    day=dt.date.fromisoformat(args.date).isoformat()
    daydir=logroot/day
    if not daydir.is_dir():raise RuntimeError('No daily field folder: '+str(daydir))
    midnight=dt.datetime.fromisoformat(day).replace(tzinfo=ZoneInfo('America/New_York')).timestamp()
    resumed_from=None
    if args.resume:
        no_controller();assert_quiet()
        safe,resumed_from=resume_status(daydir,current_boot_epoch())
        print('Resuming stopped collection; no recorder/phone restart.',flush=True)
    else:safe=safety_gate()
    stamp=dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    evidence=daydir/f'shutdown_evidence_{stamp}';evidence.mkdir()
    warnings=[]
    (evidence/'safe_status_before_stop.json').write_text(json.dumps(safe,indent=2)+'\n')
    for source in (Path('/run/tractor-phone-control/diagnostics.json'),Path('/run/tractor-position/navigation.json'),Path('/home/al/.bash_history')):
        if source.is_file():shutil.copy2(source,evidence/(source.parent.name+'_'+source.name))
    capture(['systemctl','show',*SERVICES],evidence/'services_before_stop.txt')
    print('Closing phone, producer and power logging; no further driving.',flush=True)
    # Phone has KillSignal=SIGINT: accepted-command and flight-recorder logs flush.
    stop=['tractor-startup-preflight.service','pilog.timer','pilog.service',
          'tractor-phone-arbitrator.service','calc-publish-position.service']
    stop_command = (['/usr/bin/sudo', '-n', '/usr/bin/systemctl'] if args.dashboard and os.geteuid()!=0
                    else ['systemctl'])
    if capture([*stop_command,'stop',*stop],evidence/'stop_sources.txt',timeout=120):
        warnings.append('One or more acquisition services did not stop cleanly; see stop_sources.txt')
    if capture([*stop_command,'stop','tractor-telemetry-recorder.service'],evidence/'stop_recorder.txt',timeout=120):
        warnings.append('Recorder stop reported failure; inspect manifests')
    # Services must truly be stopped before claiming a stable daily snapshot.
    assert_quiet()
    print('Verifying all daily telemetry segments...',flush=True)
    manifests={}
    for segment in sorted(daydir.glob('telemetry_*')):
        if not segment.is_dir():continue
        try:manifests[segment.name]=dict(verified=True,manifest_sha256=verify(segment))
        except Exception as exc:
            manifests[segment.name]=dict(verified=False,error=str(exc))
            warnings.append(segment.name+': incomplete/unverified preserved as raw evidence')
    if not manifests:warnings.append('No telemetry segment directories found')
    # Include root/custom nested phone logs, including prior-date sessions modified
    # today. Copy BEFORE archiving; do not modify or append to sealed segments.
    candidates=[p for p in logroot.rglob('*.jsonl') if p.is_file()
                and p.name.startswith(PHONE_PREFIXES) and daydir not in p.parents
                and relevant(p,day,midnight)]
    copied=[]
    for p in sorted(candidates):
        target=daydir/'phone_logs'/stamp/p.relative_to(logroot)
        target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
        if digest(p)!=digest(target):raise RuntimeError('Phone copy checksum mismatch: '+str(p))
        copied.append(dict(source=str(p),copy=str(target.relative_to(daydir)),sha256=digest(target)))
    all_phone=[p for p in daydir.rglob('*.jsonl') if p.name.startswith(PHONE_PREFIXES)]
    for prefix in PHONE_PREFIXES:
        if not any(p.name.startswith(prefix) for p in all_phone):warnings.append('MISSING phone log family '+prefix)
    legacy=legacy_root
    for p in sorted(legacy.glob('pursuit_log_*.csv')) if legacy.exists() else []:
        if relevant(p,day,midnight):
            dest=evidence/'external_pursuit'/p.name;dest.parent.mkdir(exist_ok=True);shutil.copy2(p,dest)
    if not list(daydir.rglob('*pursuit*.csv')):warnings.append('No pursuit CSV found in daily/legacy locations')
    capture(['journalctl','--since',day+' 00:00:00','-u',SERVICES[0],'-u',SERVICES[1],'-u',SERVICES[2],
             '-u',SERVICES[3],'-u',SERVICES[4],'-u','pilog.service','--no-pager','-o','short-iso-precise'],evidence/'service_journals_today.txt',timeout=60)
    capture(['journalctl','--since',day+' 00:00:00','_TRANSPORT=kernel','--no-pager','-o','short-iso-precise'],evidence/'kernel_today.txt',timeout=60)
    capture(['systemctl','cat',*SERVICES],evidence/'installed_units_and_dropins.txt')
    capture(['systemctl','show',*SERVICES],evidence/'services_after_stop.txt')
    capture(['git','-c','safe.directory='+str(ROOT),'status','--short'],evidence/'git_status.txt')
    capture(['git','-c','safe.directory='+str(ROOT),'log','-1','--format=fuller'],evidence/'git_commit.txt')
    capture(['ip','address'],evidence/'ip_address.txt')
    capture(['ip','route','show','table','all'],evidence/'ip_routes.txt')
    # 2026-12-11: the active dashboard writes its actual route and commit into
    # the daily folder. Only legacy field-tool runs need the package copied.
    if list(daydir.glob('phase1_pursuit_*.csv')) or list(daydir.glob('phase1_dashboard_*.txt')):
        from tractor_rpi.archive.phase1_heading.field_test_20261125 import BOUNDARY_PACKAGE,verify as verify_package
        manifest=verify_package(BOUNDARY_PACKAGE)
        mission=evidence/'mission';mission.mkdir()
        for p in (BOUNDARY_PACKAGE/'manifest.json',BOUNDARY_PACKAGE/'mission.txt',ROOT/manifest['audit_source']):
            shutil.copy2(p,mission/p.name)
    for p in evidence.glob('*.txt'):
        if p.read_text().splitlines()[0]!='exit_status=0':warnings.append('Diagnostic/stop command failed: '+p.name)
    report=dict(date=day,captured_utc=stamp,services_stopped=True,phone_copies=copied,
        resumed_from=resumed_from,safe_status_is_previously_captured=bool(resumed_from),
        telemetry_segments=manifests,warnings=warnings,
        note='All files in the daily directory, across boots/sessions, preserved. Incomplete segments retained. No originals removed. Router/base logs are separate external evidence.')
    (evidence/'collection_report.json').write_text(json.dumps(report,indent=2)+'\n')
    # Hash every daily input before tar; use tar-member verification afterward.
    files=sorted(p for p in daydir.rglob('*') if p.is_file())
    sums={str(p.relative_to(daydir)):digest(p) for p in files}
    (evidence/'DAILY_SHA256SUMS').write_text(''.join(h+'  '+n+'\n' for n,h in sums.items()))
    target=archive_home/f'field_day_{day.replace("-", "")}_{stamp}.tgz'
    print('Archiving entire daily folder; this may take a few minutes...',flush=True)
    with tarfile.open(target,'x:gz',compresslevel=3) as archive:archive.add(daydir,arcname=day)
    print('Verifying archive contents...',flush=True)
    verify_archive(target,day,sums)
    checksum=digest(target);sidecar=Path(str(target)+'.sha256')
    sidecar.write_text(checksum+'  '+target.name+'\n')
    import pwd
    account=pwd.getpwnam('al')
    for p in (target,sidecar):
        if os.geteuid()==0:
            os.chown(p,account.pw_uid,account.pw_gid)
        p.chmod(0o600)
    print(json.dumps(dict(archive=str(target),sidecar=str(sidecar),bytes=target.stat().st_size,
        sha256=checksum,files_verified=len(sums),phone_logs=len(all_phone),warnings=warnings),indent=2),flush=True)
    print('COPY BOTH FILES OFF PI AND VERIFY SHA256 BEFORE SHUTDOWN. Originals retained.',flush=True)

if __name__=='__main__':main()
