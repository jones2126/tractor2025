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

from tractor_rpi.position_model import NAVIGATION_PATH, HEADING_MASK_PATH, boot_identity, read_navigation

ROOT = Path(__file__).resolve().parents[3]
PACKAGE = ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261125_PHASE1_HEADING_DRAFT_UNTESTED'
PRODUCER = 'calc-publish-position.service'
BRIDGE = 'tractor-teensy-bridge.service'
PHONE = 'tractor-phone-arbitrator.service'
ASSISTED_AUTO_APPROVED = False  # 2026-11-25 replay found up to 19.4 deg disagreement.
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


def verify():
    data=json.loads((PACKAGE/'manifest.json').read_text())
    digest=hashlib.sha256((PACKAGE/'mission.txt').read_bytes().replace(b'\r\n',b'\n')).hexdigest()
    if digest != data['route_sha256']:
        raise RuntimeError('Mission hash differs from package manifest')
    return data


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['verify','enable','run','mask-heading','disable'])
    parser.add_argument('--stationary-engine-off-pause',action='store_true')
    candidates = parser.add_mutually_exclusive_group()
    candidates.add_argument('--ekf-observation', action='store_true',
                        help='2026-11-29: record EKF candidates only; never replace navigation')
    candidates.add_argument('--latest-heading-anchor', action='store_true',
                           help='2026-11-29: anchor gyro fallback on each new healthy native GNSS heading; EKF off')
    parser.add_argument('--seconds',type=float,default=6.)
    args=parser.parse_args(argv)
    if args.ekf_observation and args.action != 'enable':
        parser.error('--ekf-observation applies only to enable')
    if args.latest_heading_anchor and args.action != 'enable':
        parser.error('--latest-heading-anchor applies only to enable')
    meta=verify()
    if args.action=='verify':
        print(json.dumps(meta,indent=2));return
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
                if service==PRODUCER and args.ekf_observation:
                    settings+='Environment=TRACTOR_EKF_OBSERVATION=1\n'
                if service==PRODUCER and args.latest_heading_anchor:
                    settings+='Environment=TRACTOR_LATEST_HEADING_ANCHOR=1\nEnvironment=TRACTOR_EKF_OBSERVATION=0\n'
                if service==BRIDGE:
                    settings+=f'Environment=TRACTOR_EXPECTED_ROUTE_SHA256={meta["route_sha256"]}\nEnvironment=TRACTOR_COMMUNICATIONS_DEGRADED=DISABLED\n'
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
            print('Latest healthy native GNSS anchors enabled; EKF off. Manual data collection only; Auto hold unchanged.')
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
        print(f'Heading withheld from estimator for {args.seconds} s; raw GNSS unchanged. Assistance expires at 10 s.')
        return
    if not ASSISTED_AUTO_APPROVED:
        raise SystemExit('Assisted Auto is held for accuracy review (19.4 deg replay disagreement). '
                         'Use the README observation-only Manual test first; do not bypass this gate.')
    # Run as al, never via sudo: keep controller logs operator-owned.
    if input('Inspect route and start position; blades OFF. Type RUN PHASE1 BLADES OFF: ')!='RUN PHASE1 BLADES OFF':
        raise SystemExit('Aborted')
    day=dt.datetime.now(ZoneInfo('America/New_York')).strftime('%Y-%m-%d')
    folder=Path('/home/al/field_logs')/day;folder.mkdir(parents=True,exist_ok=True)
    stamp=dt.datetime.now(dt.timezone.utc).strftime('%H%M%SZ')
    controller=ROOT/'tractor_rpi/pure-pursuit/pure_pursuit_arbitrator_feed_20261031.py'
    run(sys.executable,str(controller),str(PACKAGE/'mission.txt'),
        '--arbitrator-safety-port','6015','--arbitrator-proposal-only','--phase1-supported-pose',
        '--mode','live','--gps-port','6010','--ip','127.0.0.1','--port','16004',
        '--max-speed','0.5','--tracking-window','6','--reacquire-max-advance','2',
        '--resume-stable-seconds','5','--control-port','6011','--telemetry-port','6012',
        '--pursuit-log',str(folder/f'phase1_pursuit_{stamp}.csv'))


def entrypoint(argv=None):
    try:
        main(argv)
    except (OSError, RuntimeError) as exc:
        raise SystemExit(f'Phase 1 stopped: {exc}. Inspect service status; no automatic retry or motion.') from None


if __name__=='__main__':
    entrypoint()
