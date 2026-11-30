"""2026-11-30: bounded, identity-checked left-encoder USB startup recovery.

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
MARKER = 'left-encoder-startup-checked-20261130'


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


def unowned(port):
    result = subprocess.run(['fuser',str(port)],capture_output=True,timeout=3)
    return result.returncode == 1  # 0 means owned; other errors do not permit reset.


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
                discover_device=discover, is_unowned=unowned, read_probe=probe,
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
    port = wait_device(discover_device,sleep)
    if port is None:
        return dict(status='LEFT_DEVICE_MISSING',serial=SERIAL,recovered=False)
    if not is_unowned(port):
        return dict(status='SKIPPED_PORT_OWNED_OR_CHECK_FAILED',serial=SERIAL)
    initial = read_probe(port)
    result = dict(serial=SERIAL,initial_port=port,initial=initial,recovery_attempted=False)
    if initial['bytes']:
        result['status'] = 'LEFT_REPORTING' if initial['distinct_clocks'] >= 3 else 'LEFT_BYTES_WITHOUT_HEALTHY_SAMPLES'
        return result
    if not stopped() or not is_unowned(port):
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
    if port is None or not stopped() or not is_unowned(port):
        result['status'] = 'LEFT_REDISCOVERY_OR_OWNERSHIP_FAILED'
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
