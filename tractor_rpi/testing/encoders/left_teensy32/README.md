# Left encoder Teensy 3.1/3.2 recovery

## Current normal firmware — dual startup address selection, November 28

Requested by Al after stationary ENC,L acquisition at explicit 0x43 succeeded.
Normal `left_encoder_auto` (and button-mode `left_teensy32`) now probes ONLY
0x40 and 0x43 at startup. Exactly one must acknowledge and provide three valid
AS5048B-compatible readouts: OCF set, COF/COMP flags clear, reserved low-byte
bits zero and nonzero magnetic magnitude. There is no unique chip-ID claim.
Neither/invalid/both responders or a bus error cause a locked startup fault;
no ENC samples are produced until a restart with valid evidence. The selected
address is fixed until restart. Existing same-address read retries/re-baselining
remain; communication failure never triggers runtime address discovery.

`# left_encoder_dual_address_20261128` status reports selected address, ACK and
validation flags, and startup bus fault. It repeats every five seconds so it is
visible after opening serial. Sensor settings/OTP are never written. Tick sign,
wrap, scaling and ENC/WARN output calculations are unchanged. This does not
explain or repair address-selection wiring instability. Validate actual startup,
stationary ENC rows and later motion/reboots before claiming field reliability.

Seven compile-time policy assertions cover 0x40-only, 0x43-only, neither, both,
ambiguous valid/invalid responders and individual invalid readouts. Both normal
and explicit 0x43 firmware compile; nine upload-guard/reference-parity tests pass.
`left_encoder_0x43_auto` remains a fixed-address forensic alternative; use the
normal `left_encoder_auto` for the new dual-address policy. The historical
default-0x40 descriptions below predate this update and are superseded here.
At preparation time the 4.1 is disconnected and services stopped; dual-address
firmware has not yet been uploaded. No main-controller firmware is changed.

Prepared November 18 at Al's request; exact board confirmed from yesterday's
Arduino IDE selection. Target USB serial **5879620**, currently `/dev/ttyACM4`.
Never flash the main control Teensy (serial 16883790).

PlatformIO `teensy31` is the 3.1/3.2 board target. Platform version is pinned to
the installed Windows toolchain version 5.0.0. Windows build permission was
declined. Al subsequently built Blink successfully on Tractor01 and uploaded it
using the verified left-board Program button. LED blinking was confirmed.

- `left_blink`: updated onboard LED double-flash: 100 ms on, 100 ms off,
  100 ms on, 1700 ms off; serial diagnostic identifies DOUBLE firmware.
  This temporarily replaces encoder reporting. It has no sensor/control outputs.
- `left_blink_auto`: same updated Blink, explicit no-button reboot/upload test.
  Requires left encoder to be the only connected PJRC/Teensy USB device.
- `left_encoder_auto`: original left encoder source, same isolated-board
  no-button upload guard; use to restore encoder functionality after Blink.
- `left_teensy32`: exact firmware appendix from the November 17 handoff, with
  `WHEEL_LEFT` changed from 0 to 1 and explicit Arduino.h for PlatformIO C++.
  No added LED behavior, distance/scale/filter/timing changes or I2C timeout fix.

All environments specify upload_port in the ini. The custom uploader actually
checks that port's serial identity, pins its Linux USB location, refuses another
programming-mode Teensy and waits for a brief press of ONLY the left encoder's
Program button. It then requires the sole bootloader at that location and invokes
the loader for mk20dx256. Button mode never invokes generic soft reboot. The
explicit `left_blink_auto` environment uses the documented loader -s/-w options
only after verifying the left encoder is the sole connected Teensy. Keep the
control 4.1 disconnected throughout this test; do not reconnect it mid-upload.
The stock PlatformIO teensy-cli path invokes generic reboot rather than selecting
the serial upload_port; simply declaring upload_port is insufficient here.

Keep tractor stopped, engine off, phone Pause. Position producer must remain stopped;
recorder, phone and bridge may remain active. No reboot or control Teensy upload.

```bash
cd /home/al/tractor2025
pio run -d tractor_rpi/testing/encoders/left_teensy32 -e left_blink -t upload
```

Wait for the verified-left-board prompt, then briefly press only its Program
button within 90 seconds. Do not press the main controller's button. No physical
USB change is needed if the configured port still matches the verified serial.
The guard refuses mismatches; inspect current ports before editing the ini.

For the no-button test, build/upload together with:

```bash
pio run -d tractor_rpi/testing/encoders/left_teensy32 -e left_blink_auto -t upload
```

Do not press Program in that test. The expected change from the first deployed
one-second blink is a short double-flash followed by a long pause. The first
manual Blink upload succeeded with firmware HEX SHA256
`dd60d29ef7329a4a61a2992979c266c5da398196267eb9925ce5dd71b5cd253a`.
Al confirmed the no-button upload succeeded and the double-flash pattern ran on
November 18, after overriding the changed Linux port from ttyACM4 to ttyACM0.
USB cable placement had not changed. Success establishes automatic upload
from this running USB-responsive Blink; it does not guarantee recovery from hung
encoder/I2C firmware without pressing Program.

Confirm double-flash and the `LEFT_ENCODER_BLINK_DOUBLE_20261118` diagnostic.
Then restore encoder functionality using the same command with `-e left_teensy32`.
Alternatively use `-e left_encoder_auto` with the 4.1 still disconnected for a
no-button restore from responsive Blink. Supply the current left-encoder port
with `--upload-port`; Linux ttyACM numbers are not persistent device identities.
Require actual `ENC,L` or diagnostic `ERR,L` output before restarting the position
producer. Blink success shows the MCU/flash/LED path, not sensor/I2C health or
root-cause resolution. Preserve the raw serial capture; do not claim calibration.

Source handoff SHA256:
`5bb141fb99f9346c7e47edae5c024ad664dfd8713d110cc02577ea7d50a16e5b`.

References:
- https://docs.platformio.org/en/latest/boards/teensy/teensy31.html
- https://www.pjrc.com/teensy/loader_cli.html

## December 1, 2026 — indefinite initial address discovery

Normal `left_encoder_auto` now retries initial discovery of 0x40/0x43 every
two seconds indefinitely, including beyond 60 seconds. Before success it emits
`ERR,L,<device_ms>,address_discovery_wait attempt=N retry_ms=2000 ...` with ACK,
validation and bus-fault fields. It emits no `ENC,L` or fabricated movement.
The Pi already parses these as encoder errors and records them as events;
preflight stays failed and stationary IMU calibration waits for valid wheels.

Each attempt clears the previous attempt's probe results/bus-fault flag. Exactly
one responding, validated sensor is required. Two responders, neither responder,
invalid register data or a bus fault leaves discovery pending. After selection,
`# address_selected,side=L,addr=0x...,attempt=N` is emitted and that address stays
locked until restart. Ordinary read failures retry the selected address, never
switch sensors. First successful angle establishes a baseline; earlier movement
cannot be reconstructed. Existing signs, tick wrap, speed/filter and ENC format
are unchanged. No configuration/OTP writes or automatic firmware flashing.

The firmware identity is `left_encoder_dual_address_20261201`. Waiting discovery
reports `selection_locked_until_restart=0`, changing to 1 after selection.
The explicit `left_encoder_0x43_auto` forensic build retries only 0x43.
Both targets compiled on Windows; upload/field verification is still required.
The compile-time retry checks include >60 s and millis rollover; Python tests
verify error/banner parser compatibility and original motion/output parity.
This does not add a USB reconnect loop or fix unresponsive hardware/I2C calls.

## Temporary I2C diagnostic — November 28, 2026

Al observed persistent `ERR,L,...i2c_fail err=2 addr=0x40` after physical USB
power cycling and successful re-upload of the original encoder firmware. USB
and sketch execution work; sensor acknowledgement remains absent. No root cause
is established. `uhubctl` reported port off/on, but device clock did not reset;
physical cable removal did reset the clock, without clearing the I2C error.

Environment `left_i2c_scan_auto` builds only `src/i2c_scan.cpp`. It uses the same
Teensy 3.2 target, pinned platform and isolated-board upload guard. No change to
`main.cpp`. Default Wire pins are SDA 18 / SCL 19; scans 0x08 through 0x77 at
100 kHz, reports acknowledgements, the 0x40 result and digital idle pin levels.
No configuration/EEPROM writes or intentional GPIO bus-clear pulses.
Digital HIGH does not prove correct sensor supply or external pullups.

The first field scan consistently found only `0x43`; `0x40` returned address
NACK. AS5048B hardware address pins A2/A1 select the two low address bits, so
0x43 is a plausible encoder address, not yet a confirmed identity. The follow-up
diagnostic reads six readout registers 0xFA-0xFF at acknowledging addresses in
0x40-0x43 and prints AGC, raw diagnostic flags, magnitude and 14-bit angle.
It writes only the read-register pointer, never sensor settings or OTP. No
permanent encoder address is changed. Plausible registers plus angle response
to safe magnet/sensor movement are needed before choosing an encoder address.
Datasheet: https://cdn.sparkfun.com/assets/e/d/e/1/d/AS5048_DS000298_4-00.pdf

The diagnostic replaces running encoder firmware temporarily and produces no
`ENC,L` samples. Keep producer, phone and main bridge stopped; engine off and
main control Teensy 4.1 disconnected. Only left serial 5879620 may be attached
as a Teensy during automatic upload. Resolve current tty by serial identity.
Upload using `-e left_i2c_scan_auto`; capture at least 10 seconds of its serial
output. Restore with `-e left_encoder_auto` using the same identity guard before
reconnecting the main controller or restarting acquisition. Valid encoder rows
and a fresh stationary preflight are still required afterward.

Pin reference: https://www.pjrc.com/teensy/td_libs_Wire.html

## Explicit left address 0x43 candidate — November 28, 2026

Operator's readout at 0x43: AGC 37, diagnostic 0x01, magnitude 4705-4706,
angle 10743-10746 ticks (about 236.05 degrees). This is consistent with AS5048B
readout, OCF set, COF/COMP flags clear. Motion response and address stability
across subsequent boots remain to be checked. Why it differs from historical
0x40 is not established; inspect address-selection wiring/jumpers when practical.

`left_encoder_0x43_auto` builds the normal left encoder at explicit 0x43, using
the same sole-Teensy upload guard. It restores ENC,L output rather than scanner
output. No automatic address selection, OTP writes or changed tick/sign/scaling
logic. Original `left_encoder_auto` and `left_teensy32` retain default 0x40.
The sketch startup comment reports the compiled address. Both address builds
compile; nine guard/reference-parity tests pass. Use serial 5879620 to resolve
the current port. Do not use the default 0x40 environment to restore the observed
0x43 sensor. Al subsequently uploaded this build on November 28: direct serial
read showed 51 ENC,L rows spanning 5 seconds, 100 ms device intervals, no ERR
rows and parked delta ticks -5 through +5. This validates stationary acquisition
at 0x43 only; moving direction/distance and reboot/address stability remain to
be checked. Main controller was disconnected and acquisition services stopped.
