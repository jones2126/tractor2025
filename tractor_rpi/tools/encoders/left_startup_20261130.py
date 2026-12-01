"""2026-11-30 startup recovery; ownership diagnostics/retry updated 2026-12-01.

ExecStartPre only; never flashes firmware or changes I2C settings. A silent
5879620 may receive one USB deauthorization/authorization per boot. Any bytes,
including firmware ERR rows, suppress that recovery. Failure leaves readiness
failed while allowing the established GNSS producer to start.
"""
from pathlib import Path
import argparse
import json
import os
import subprocess
import time

SERIAL = '5879620'
USB_ROOT = Path('/sys/bus/usb/devices')
RUNTIME = Path('/run/tractor-position')
MARKER = 'left-encoder-startup-checked-20261201'
OWNERSHIP_ATTEMPTS = 8


def producer_stopped():
    result = subprocess.run(['systemctl','show','calc-publish-position.service',
                             '-p','ActiveState','-p','MainPID'],
                            capture_output=True,text=True,timeout=3,check=True)
    state = dict(line.split('=',1) for line in result.stdout.splitlines())
    return state.get('MainPID') == '0' and state.get('ActiveState') in ('inactive','failed','activating')


def discover():
    from serial.tools import list_ports
    ports = [p for p in list_ports.comports() if p.serial_number == SERIAL]
    if len(ports) > 1:
        raise RuntimeError('Ambiguous left encoder serial identity')
    if not ports:
        return None
    port = ports[0]
    if (port.vid,port.pid) != (0x16c0,0x0483):
        raise RuntimeError('Unexpected USB identity for left encoder')
    return port.device


def ownership_check(port):
    """Retain the evidence that used to disappear into a Boolean skip."""
    try:
        result = subprocess.run(['fuser',str(port)],capture_output=True,text=True,timeout=2)
        detail=dict(returncode=result.returncode,stdout=result.stdout.strip()[:500],
                    stderr=result.stderr.strip()[:500])
        detail['unowned']=result.returncode==1 and not detail['stdout'] and not detail['stderr']
        pids=[x for x in result.stdout.split() if x.isdigit()]
        if pids:
            names=subprocess.run(['ps','-p',','.join(pids),'-o','pid=,comm='],
                                 capture_output=True,text=True,timeout=1)
            detail['owners']=names.stdout.strip()[:500]
        return detail
    except (OSError,subprocess.TimeoutExpired) as exc:
        return dict(unowned=False,error=str(exc))


def unowned(port):
    return ownership_check(port)['unowned']


def probe(port):
    import serial
    from tractor_rpi.position_model import parse_encoder
    total = samples = 0
    clocks = set()
    deadline = time.monotonic()+4
    with serial.Serial(port,115200,timeout=.25,exclusive=True) as device:
        while time.monotonic() < deadline:
            line = device.readline(2049)
            total += len(line)
            if not line:
                continue
            try:
                kind,data = parse_encoder(line,'L')
                if kind == 'sample':
                    samples += 1
                    clocks.add(data['device_ms'])
            except (ValueError,UnicodeError):
                pass
    return dict(bytes=total,samples=samples,distinct_clocks=len(clocks))


def target_usb(root):
    matches = [p.parent for p in root.glob('*/serial') if p.read_text().strip() == SERIAL]
    if len(matches) != 1:
        raise RuntimeError('Expected exactly one left encoder sysfs device')
    target = matches[0]
    verify_identity(target)
    return target


def verify_identity(target):
    if ((target/'serial').read_text().strip() != SERIAL
            or (target/'idVendor').read_text().strip().lower() != '16c0'
            or (target/'idProduct').read_text().strip().lower() != '0483'):
        raise RuntimeError('Refusing USB action: target identity changed')
    return target


def wait_device(discover_device, sleep):
    # Fixed iteration bound also makes the wait easy to exercise without hardware.
    for _ in range(20):
        port = discover_device()
        if port:
            return port
        sleep(.5)
    return None


def run_startup(runtime=RUNTIME, usb_root=USB_ROOT, *, stopped=producer_stopped,
                discover_device=discover, is_unowned=ownership_check, read_probe=probe,
                sleep=time.sleep):
    if not stopped():
        return dict(status='SKIPPED_PRODUCER_RUNNING',serial=SERIAL)
    runtime.mkdir(parents=True,exist_ok=True)
    marker = runtime/MARKER
    try:
        with marker.open('x') as handle:
            handle.write('One startup check claimed; repeat service starts must not repeat USB recovery.\n')
    except FileExistsError:
        return dict(status='ALREADY_CHECKED_THIS_BOOT',serial=SERIAL)
    checks=[]
    def ownership(port,phase,wait=False):
        for attempt in range(OWNERSHIP_ATTEMPTS if wait else 1):
            raw=is_unowned(port)
            detail=raw if isinstance(raw,dict) else dict(unowned=bool(raw))
            checks.append(dict(phase=phase,attempt=attempt+1,port=port,**detail))
            if detail.get('unowned') is True:return True
            if wait and attempt<OWNERSHIP_ATTEMPTS-1:sleep(2)
        return False
    def release_unattempted():
        # An ownership/missing-device skip is not a completed USB recovery.
        # The next service start may check again; never retry a USB action.
        marker.unlink(missing_ok=True)
    port = wait_device(discover_device,sleep)
    if port is None:
        release_unattempted()
        return dict(status='LEFT_DEVICE_MISSING',serial=SERIAL,recovered=False)
    if not ownership(port,'before_probe',wait=True):
        release_unattempted()
        return dict(status='SKIPPED_PORT_OWNED_OR_CHECK_FAILED',serial=SERIAL,ownership_checks=checks)
    if not stopped():
        release_unattempted()
        return dict(status='SKIPPED_PRODUCER_RUNNING',serial=SERIAL,ownership_checks=checks)
    try:
        initial = read_probe(port)
    except Exception as exc:
        release_unattempted()
        return dict(status='LEFT_PROBE_FAILED',serial=SERIAL,error=str(exc),ownership_checks=checks)
    result = dict(serial=SERIAL,initial_port=port,initial=initial,recovery_attempted=False,ownership_checks=checks)
    if initial['bytes']:
        result['status'] = 'LEFT_REPORTING' if initial['distinct_clocks'] >= 3 else 'LEFT_BYTES_WITHOUT_HEALTHY_SAMPLES'
        return result
    if not stopped() or not ownership(port,'before_usb'):
        release_unattempted()
        result['status'] = 'SKIPPED_OWNER_CHANGED'
        return result
    target = target_usb(usb_root)
    result.update(usb_path=str(target),recovery_attempted=True)
    verify_identity(target)
    (target/'authorized').write_text('0')
    try:
        sleep(2)
    finally:
        # Restore authorization even on interruption, but never a changed device.
        verify_identity(target)
        (target/'authorized').write_text('1')
    port = wait_device(discover_device,sleep)
    if port is None or not stopped() or not ownership(port,'after_usb',wait=True):
        result['status'] = 'LEFT_REDISCOVERY_OR_OWNERSHIP_FAILED'
        return result
    if not stopped():
        result['status']='SKIPPED_PRODUCER_RUNNING_AFTER_USB'
        return result
    final = read_probe(port)
    result.update(final_port=port,final=final,
                  status='LEFT_RECOVERED' if final['distinct_clocks'] >= 3 else 'LEFT_STILL_UNHEALTHY')
    return result


def main(argv=None):
    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    try:
        if os.geteuid() != 0:
            raise RuntimeError('Startup recovery requires root')
        result = run_startup()
    except Exception as exc:
        result = dict(status='LEFT_STARTUP_CHECK_FAILED',serial=SERIAL,error=str(exc))
    print('LEFT ENCODER STARTUP: '+json.dumps(result),flush=True)
    # Never suppress GNSS acquisition because this diagnostic/recovery failed.
    # Full producer sampling and canonical preflight still judge actual readiness.
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
