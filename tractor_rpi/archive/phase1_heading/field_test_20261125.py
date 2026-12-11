"""Phase 1 field tool (2026-11-25); failure reporting corrected 2026-11-28.

DRAFT - UNTESTED IN THE FIELD. No action occurs merely by importing this tool.
"""
import argparse
import datetime as dt
from zoneinfo import ZoneInfo
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
import shlex

from tractor_rpi.position_model import NAVIGATION_PATH, HEADING_MASK_PATH, boot_identity, read_navigation

ROOT = Path(__file__).resolve().parents[3]
PACKAGE = ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261125_PHASE1_HEADING_DRAFT_UNTESTED'
PRODUCER = 'calc-publish-position.service'
BRIDGE = 'tractor-teensy-bridge.service'
PHONE = 'tractor-phone-arbitrator.service'
ASSISTED_AUTO_APPROVED = False  # 2026-11-25 replay found up to 19.4 deg disagreement.
BOUNDARY_PACKAGE = ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261130_IMU_BOUNDARY_AUTO_DRAFT_UNTESTED'
POSITION_PACKAGE = ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED'
ENCODER_CALIBRATION = POSITION_PACKAGE/'encoder_calibration.json'
SYSTEMD_RUNTIME = Path('/run/systemd/system')
PREFLIGHT = [sys.executable, '-m', 'tractor_rpi.tractor_preflight', '--expected-firmware',
             'teensy_main_20261110_rpi_command_lease_v5', '--confirm-engine-off', '--heading-wait-seconds','120']


def run(*args):
    try:
        subprocess.run(list(args), cwd=ROOT, check=True)
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(f'Command failed (exit {exc.returncode}): {" ".join(map(str,args))}') from None


def require_preflight(*, before_activation, action='enable'):
    """A failed readiness check is an expected stop, not a Python crash."""
    result = subprocess.run(PREFLIGHT, cwd=ROOT, check=False)
    if result.returncode:
        if before_activation:
            message = ('Activation stopped: initial preflight failed. No Phase 1 settings '
                       'or services were changed by this attempt. Resolve the failed '
                       'checks before trying enable again.')
        elif action == 'disable':
            message = ('Rollback settings removed, but follow-up preflight failed. '
                       'Keep stopped in Pause; inspect the remaining failed checks '
                       'before driving. No test settings were re-enabled.')
        else:
            message = ('Validation stopped: preflight failed after the service changes. '
                       'Those changes remain applied; do not drive or select Auto. '
                       'Inspect diagnostics. Use disable while stopped, engine off '
                       'and handheld Pause to remove temporary test settings.')
        raise SystemExit(message)


def verify(package=None):
    package=package or PACKAGE
    data=json.loads((package/'manifest.json').read_text())
    digest=hashlib.sha256((package/'mission.txt').read_bytes().replace(b'\r\n',b'\n')).hexdigest()
    if digest != data['route_sha256']:
        raise RuntimeError('Mission hash differs from package manifest')
    if data.get('audit_source'):
        audit=ROOT/data['audit_source']
        if hashlib.sha256(audit.read_bytes().replace(b'\r\n',b'\n')).hexdigest()!=data['audit_sha256']:
            raise RuntimeError('Waypoint audit differs from boundary package manifest')
    if data.get('encoder_calibration_sha256'):
        from tractor_rpi.calc_publish_position import load_scales
        _,digest=load_scales(package/'encoder_calibration.json')
        if digest!=data['encoder_calibration_sha256']:raise RuntimeError('Encoder calibration differs from package manifest')
    return data


def require_boundary_runtime(meta, position_assisted=False):
    """2026-11-30: reject a mixed old/new installation before live proposals."""
    for service in (PRODUCER,BRIDGE):
        result=subprocess.run(['systemctl','show',service,'--property=Environment','--value'],
                              capture_output=True,text=True,check=False)
        if result.returncode:raise RuntimeError('Cannot verify boundary runtime service settings')
        env=dict(item.split('=',1) for item in shlex.split(result.stdout) if '=' in item)
        if (env.get('TRACTOR_POSITION_ASSISTANCE')=='1') != position_assisted:
            raise RuntimeError('Position-assistance runtime differs from selected package')
        if env.get('TRACTOR_PHASE1_SUPPORTED_POSE')!='1':raise RuntimeError('Enable the boundary package first')
        if service==PRODUCER and (env.get('TRACTOR_LATEST_HEADING_ANCHOR')!='1' or env.get('TRACTOR_EKF_OBSERVATION')!='0'):
            raise RuntimeError('Boundary test requires latest native anchors and EKF OFF')
        if service==BRIDGE and env.get('TRACTOR_EXPECTED_ROUTE_SHA256')!=meta['route_sha256']:
            raise RuntimeError('Bridge route identity differs from boundary package')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['verify','enable','run','mask-heading','disable','dashboard'])
    parser.add_argument('--dashboard',action='store_true',help='Internal authenticated dashboard-start path; run only')
    parser.add_argument('--stationary-engine-off-pause',action='store_true')
    candidates = parser.add_mutually_exclusive_group()
    candidates.add_argument('--ekf-observation', action='store_true',
                        help='2026-11-29: record EKF candidates only; never replace navigation')
    candidates.add_argument('--latest-heading-anchor', action='store_true',
                           help='2026-11-29: anchor gyro fallback on each new healthy native GNSS heading; EKF off')
    parser.add_argument('--seconds',type=float,default=6.)
    parser.add_argument('--boundary-auto',action='store_true',
                        help='2026-11-30 full previously driven boundary, 5 s IMU allowance, CTE/steering test')
    parser.add_argument('--position-assisted',action='store_true',help='2026-12-01: reviewed encoder position, shared 5 s allowance; requires --boundary-auto')
    args=parser.parse_args(argv)
    if args.position_assisted and not args.boundary_auto:parser.error('--position-assisted requires --boundary-auto')
    if args.dashboard and (args.action!='run' or not args.boundary_auto):
        parser.error('--dashboard requires run --boundary-auto')
    if args.ekf_observation and args.action != 'enable':
        parser.error('--ekf-observation applies only to enable')
    if args.latest_heading_anchor and args.action != 'enable':
        parser.error('--latest-heading-anchor applies only to enable')
    if args.boundary_auto and args.ekf_observation:parser.error('Boundary Auto requires EKF OFF')
    if args.boundary_auto and args.action=='enable':args.latest_heading_anchor=True
    package=POSITION_PACKAGE if args.position_assisted else BOUNDARY_PACKAGE if args.boundary_auto else PACKAGE
    meta=verify(package) if args.boundary_auto else verify()
    if args.action=='verify':
        print(json.dumps(meta,indent=2));return
    if args.action=='dashboard':
        if not args.boundary_auto:parser.error('dashboard requires --boundary-auto')
        from tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201 import main as dashboard_main
        dashboard_main(position_assisted=args.position_assisted);return
    if args.action in ('enable','disable'):
        if not args.stationary_engine_off_pause:
            parser.error('Stop, engine OFF, blades OFF, handheld Pause; supply --stationary-engine-off-pause')
        # Full existing readiness/actual-Pause gate before any service mutation.
        if args.action == 'enable':
            print('Checking initial preflight; Phase 1 settings have not been changed.', flush=True)
            require_preflight(before_activation=True)
        for service in (PRODUCER,BRIDGE):
            target=SYSTEMD_RUNTIME/(service+'.d')/'phase1-heading.conf'
            if args.action=='enable':
                target.parent.mkdir(parents=True,exist_ok=True)
                settings='[Service]\nEnvironment=TRACTOR_PHASE1_SUPPORTED_POSE=1\n'
                settings+='Environment=TRACTOR_POSITION_ASSISTANCE='+('1' if args.position_assisted else '0')+'\n'
                if service==PRODUCER and args.position_assisted:
                    settings+=f'Environment=TRACTOR_ENCODER_CALIBRATION={ENCODER_CALIBRATION}\n'
                if service==PRODUCER and args.ekf_observation:
                    settings+='Environment=TRACTOR_EKF_OBSERVATION=1\n'
                if service==PRODUCER and args.latest_heading_anchor:
                    settings+='Environment=TRACTOR_LATEST_HEADING_ANCHOR=1\nEnvironment=TRACTOR_EKF_OBSERVATION=0\n'
                if service==BRIDGE:
                    settings+=f'Environment=TRACTOR_EXPECTED_ROUTE_SHA256={meta["route_sha256"]}\nEnvironment=TRACTOR_COMMUNICATIONS_DEGRADED=5S_TIME_ONLY\n'
                target.write_text(settings)
            elif target.exists():
                target.unlink()
        if HEADING_MASK_PATH.exists():HEADING_MASK_PATH.unlink()
        print('Temporary settings '+('written' if args.action=='enable' else 'removed')+
              '; applying service changes. On failure, inspect service status before retrying.', flush=True)
        run('systemctl','daemon-reload')
        run('systemctl','restart',PRODUCER,BRIDGE)
        run('systemctl','start',PHONE)
        require_preflight(before_activation=False, action=args.action)
        print('Temporary boot-only Phase 1 settings '+('enabled' if args.action=='enable' else 'removed'))
        if args.ekf_observation:
            print('EKF observation enabled: candidates recorded only; existing navigation and Auto hold unchanged.')
        if args.latest_heading_anchor:
            print('Latest healthy native GNSS anchors enabled; EKF off. '+
                  ('Boundary test prepared; remain in Pause until controller ready.' if args.boundary_auto else 'Original observation-only Auto hold unchanged.'))
        return
    nav=read_navigation(time.monotonic())
    if not nav or not nav.get('supported'):
        raise RuntimeError('Fresh supported Phase 1 pose required; inspect producer and preflight')
    if args.action=='mask-heading':
        if not 0 < args.seconds <= 15:
            parser.error('--seconds must be in (0,15]')
        if not nav.get('heading_confirmed'):
            raise RuntimeError('Start a mask only with confirmed GNSS heading')
        mask=dict(boot_id=boot_identity(),start=time.monotonic(),duration_s=args.seconds)
        tmp=HEADING_MASK_PATH.with_suffix('.tmp');tmp.write_text(json.dumps(mask));tmp.replace(HEADING_MASK_PATH)
        print(f'Heading withheld from estimator for {args.seconds} s; raw GNSS unchanged. Assistance expires at 5 s.')
        return
    if not (meta.get('assisted_auto_approved') if args.boundary_auto else ASSISTED_AUTO_APPROVED):
        raise SystemExit('Assisted Auto is held for accuracy review (19.4 deg replay disagreement). '
                         'Use the README observation-only Manual test first; do not bypass this gate.')
    if args.boundary_auto:
        if nav.get('assisted_limit_s')!=5. or nav.get('heading_alignment')!='SOURCE_TIME_GYRO_ALIGNED':
            raise RuntimeError('Old producer or wrong assistance policy; update and re-enable while engine off')
        if not nav.get('heading_confirmed'):raise RuntimeError('Start boundary controller with healthy GNSS heading')
        if args.position_assisted:
            from tractor_rpi.calc_publish_position import load_scales
            _,calibration_id=load_scales(ENCODER_CALIBRATION)
            if (nav.get('position_assistance_enabled') is not True or not nav.get('position_confirmed')
                    or not nav.get('position_assistance_ready') or nav.get('encoder_calibration_id')!=calibration_id):
                raise RuntimeError('Position assistance not ready, confirmed or using reviewed scales')
        require_boundary_runtime(meta, True) if args.position_assisted else require_boundary_runtime(meta)
        if subprocess.run(['pgrep','-f','[p]ure_pursuit.*20261031.py'],capture_output=True).returncode!=1:
            raise RuntimeError('Pure Pursuit already running or process ownership check unavailable')
        # Engine may now be running: do not arm/restart calibration here.
        run(*[v for v in PREFLIGHT if v!='--confirm-engine-off'])
    # Run as al, never via sudo: keep controller logs operator-owned.
    if not args.dashboard and input('Inspect route and start position; blades OFF. Type RUN PHASE1 BLADES OFF: ')!='RUN PHASE1 BLADES OFF':
        raise SystemExit('Aborted')
    day=dt.datetime.now(ZoneInfo('America/New_York')).strftime('%Y-%m-%d')
    folder=Path('/home/al/field_logs')/day;folder.mkdir(parents=True,exist_ok=True)
    stamp=dt.datetime.now(dt.timezone.utc).strftime('%H%M%SZ')
    if args.dashboard:print('RUN_TRANSCRIPT: '+str(folder/f'phase1_dashboard_{stamp}.txt'),flush=True)
    controller=ROOT/'tractor_rpi/pure-pursuit/pure_pursuit_arbitrator_feed_20261031.py'
    controller_args=[sys.executable,str(controller),str(package/'mission.txt'),
        '--arbitrator-safety-port','6015','--arbitrator-proposal-only','--phase1-supported-pose',
        '--mode','live','--gps-port','6010','--ip','127.0.0.1','--port','16004',
        '--max-speed',str(meta.get('maximum_speed_mps',.5)),'--tracking-window','6','--reacquire-max-advance','2',
        '--resume-stable-seconds','5','--control-port','6011','--telemetry-port','6012',
        '--pursuit-log',str(folder/f'phase1_pursuit_{stamp}.csv')]
    if args.boundary_auto:controller_args+=['--audit-file',str(ROOT/meta['audit_source'])]
    run(*controller_args)


def entrypoint(argv=None):
    try:
        main(argv)
    except (OSError, RuntimeError) as exc:
        raise SystemExit(f'Phase 1 stopped: {exc}. Inspect service status; no automatic retry or motion.') from None


if __name__=='__main__':
    entrypoint()
