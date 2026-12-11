"""2026-12-01 mission adapter: reuse dashboard/voice, current boundary starter.

No new service, recorder or motion authority. Start button starts Pure Pursuit
in operator Pause; mechanical transmission release is operator-confirmed only.
"""
import importlib.util
import subprocess
import sys
import threading
from tractor_rpi.archive.phase1_heading import field_test_20261125 as field
from tractor_rpi.position_model import read_navigation


def configure(position_assisted=False):
    package=field.POSITION_PACKAGE if position_assisted else field.BOUNDARY_PACKAGE
    source=field.ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261104_PHONE_ARBITRATOR_OUTER_PERIMETER_DRAFT_UNTESTED/mission_dashboard_production_20261109.py'
    spec=importlib.util.spec_from_file_location('boundary_production_dashboard',source)
    production=importlib.util.module_from_spec(spec);spec.loader.exec_module(production)
    dashboard=production.dashboard
    manifest=field.verify(package)
    dashboard.MISSION=package/'mission.txt'
    dashboard.AUDIT=field.ROOT/manifest['audit_source']
    dashboard.LAUNCHER=field.ROOT/'tractor_rpi/archive/phase1_heading/field_test_20261125.py'

    def safe_to_start(state):
        ok,reason=production.legacy_safe_to_start(state)
        if not ok:return ok,reason
        arb=state.snapshot()['bridge'].get('rpi_arbitrator',{})
        if arb.get('requested_mode')!='PAUSE' or arb.get('actual_serial_output')!='PAUSE':
            return False,'Phone request and actual bridge output must both be Pause'
        if arb.get('phone_link_fresh') is not True:return False,'Phone link is not fresh'
        if arb.get('scheduler_fault_latched') is not False or arb.get('additional_local_faults')!=[]:
            return False,'Bridge scheduler/local fault or missing health fields'
        nav=read_navigation(dashboard.time.monotonic())
        if not nav or not nav.get('supported') or not nav.get('heading_confirmed') or not nav.get('position_confirmed'):
            return False,'Fresh confirmed supported pose required to start'
        if nav.get('assisted_limit_s')!=5. or nav.get('heading_alignment')!='SOURCE_TIME_GYRO_ALIGNED':
            return False,'Wrong producer version or assistance policy'
        if position_assisted and (not nav.get('position_assistance_enabled') or not nav.get('position_assistance_ready')):
            return False,'Encoder-assisted position not ready'
        return True,''

    def start_mission(state):
        ok,reason=safe_to_start(state)
        if not ok:raise RuntimeError(reason)
        with state.lock:
            if state.process is not None:raise RuntimeError('A mission is already active')
            state.controller={};state.controller_time=0.;state.output.clear()
            state.process_state='STARTING'
            process=subprocess.Popen([sys.executable,'-u','-m',
                'tractor_rpi.archive.phase1_heading.field_test_20261125','run','--boundary-auto','--dashboard']+(['--position-assisted'] if position_assisted else []),
                cwd=str(field.ROOT),stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                text=True,bufsize=1,start_new_session=True)
            state.process=process
        threading.Thread(target=dashboard.process_output,args=(state,process),daemon=True).start()
        threading.Thread(target=dashboard.process_waiter,args=(state,process),daemon=True).start()

    dashboard.safe_to_start=safe_to_start
    dashboard.start_mission=start_mission
    dashboard.HTML=dashboard.HTML.replace('Tractor01 — production phone-controlled outer perimeter',
        'Tractor01 — IMU-assisted boundary Auto test')
    dashboard.HTML=dashboard.HTML.replace('Automatic recovery is enabled.',
        'Select handheld Pause and review readiness before Auto.')
    dashboard.HTML=dashboard.HTML.replace('automatic recovery may advance at most 5 m.',
        'reacquisition stays within 2 m of route progress.')
    dashboard.HTML=dashboard.HTML.replace("fact('Cross-track / lateral yt',fmt(c.cross_track_err_m,3)+' / '+fmt(c.yt_m,3)+' m')",
        "fact('Route CTE / lookahead yt',fmt(c.route_cross_track_err_m,3)+' / '+fmt(c.yt_m,3)+' m')+fact('Heading source / assistance',String(c.heading_source||'—')+' / '+fmt(c.heading_assisted_elapsed_s,2)+' s')+fact('Position source',String(c.position_source||'GNSS'))")
    original="if(reason.includes('RADIO_LOSS')||reason.includes('stale or no Teensy status')){"
    dashboard.HTML=dashboard.HTML.replace(original,
        "if((reason.includes('Phase 1 producer pose support')||reason.includes('Producer pose:'))){key='pose-loss';message='Position or heading support lost. Select handheld Pause and inspect the dashboard.';safetyStopActive=true;}else "+original)
    note=('Before Start Mission: parked, handheld PAUSE, physical transmission disengaged. '
          'After READY FOR GUARDED AUTO: remain in PAUSE, engage transmission, then select AUTO. '
          'The dashboard cannot sense the physical transmission release. '
          'IMU heading: less than 5 seconds, speed cap 0.5 m/s; RTK Fixed position required.')
    dashboard.HTML=dashboard.HTML.replace('<body>','<body><p style="padding:12px;background:#fff3cd;color:#222">'+note+'</p>',1)
    if position_assisted:
        dashboard.HTML=dashboard.HTML.replace('IMU-assisted boundary Auto test','IMU and encoder assisted boundary Auto test').replace('IMU heading: less than 5 seconds, speed cap 0.5 m/s; RTK Fixed position required.','Position or heading assistance: shared 5 seconds, speed cap 0.5 m/s.')
    return dashboard


def main(position_assisted=False):
    dashboard=configure(position_assisted)
    # Parent CLI action is not understood by the inherited dashboard argument parser.
    sys.argv=[str(field.BOUNDARY_PACKAGE/'dashboard')]
    print('Boundary dashboard with existing START VOICE GUIDANCE. Keep handheld Pause; blades OFF.',flush=True)
    dashboard.main()


if __name__=='__main__':main()
