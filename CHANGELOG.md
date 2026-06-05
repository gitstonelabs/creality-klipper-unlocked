# Changelog

All notable changes to creality-klipper-unlocked. This is a local repository and is not published.

The format follows Keep a Changelog. Maturity ladder: stub, scaffold, source-drafted, beta, release.

## [0.1.0] - 2026-06-05

First assembly of the unlocked stack: the complete set of Creality Hi Klipper extra modules collected in one repo, with the proprietary `*.cpython-39.so` wrappers replaced by open GPL-3.0 Python. Each module is named to match its Klipper `[section]` so it loads in place of the stock binary with no loader change. The RS485 modules share one transport, one `0xF7` frame format, and CRC-8 (poly `0x07`, init `0x00`).

### Added

- `extras/serial_485.py` (beta): RS485 half-duplex transport, the foundation the other RS485 modules use. Reverse-engineered from `auto_addr` usage, live `klippy.log` frames, and `.so` strings.
- `extras/creality_cfs.py` (beta, tested on stock): CFS multi-material filament system. Bundled copy kept feature-parallel with the standalone `creality-cfs-klipper` upstream. Carries the v1.1.1 cross-reference against the stock `box_wrapper` and the rest of the on-board CFS stack.
- `extras/motor_control.py` (pre-alpha): X/Y closed-loop FOC servo manager over the `0xF7` bus, 52-param FOC protocol decoded. Scoped to a repaired printer (one servo swapped to STEP/DIR): tolerates a missing servo, registers no stall endstop, no-ops post-home protection for absent motors. Ready-time bus I/O still to be deferred. Servo provision/flash not implemented.
- `extras/box.py` (pre-alpha): CFS box control over the shared `serial_485` transport. 7 confirmed commands wired; the rest registered as stubs; every `BOX_*` G-code registered so `box.cfg` loads. Ready-time bus I/O still to be deferred.
- `extras/steer.py` (source-drafted): CFS camera/steer module (addr `0x41`, GET_STATE `0x0A` heartbeat). Reimplemented from Creality's own open `steer_wrapper.py` (steer was never a withheld blob) with four behavior-equivalent bug fixes.
- `extras/filament_rack.py` (alpha as a stub): intentional no-op that keeps Klipper booting and resolves `FILAMENT_RACK_*` / `BOX_NOZZLE_*` commands without the RFID hardware.
- `extras/external_material.py` (stub): external-material / RFID reader (addr `0x11`).
- `extras/auto_addr.py` (source-drafted): RS485 device auto-addressing; `0xF7` auto-discovery, persistent UID table, online-state machine. Cross-checked against the on-device helper.
- `extras/io_remap.py` (as-shipped): Creality's already-open GPL Python for GPIO pin-remap on X contact-homing, included verbatim and attributed to Creality / `CrealityOfficial/Hi_Klipper`. This was never a `.so`.
- `README.md`, `docs/STATUS.md`, this changelog, and the GPL writeup pointer.

### Pending (not in this assembly)

- `extras/prtouch_v3.py` (source-drafted): strain-gauge nozzle probe. Contract confirmed from the binary, contact-solve math byte-exact vs stock touches, buffer compression cracked and verified. Being finalized in a separate fix pass and added last; not present in `extras/` as of this entry.

### Known issues

- `motor_control.py` and `box.py` perform synchronous RS485 I/O in a `klippy:ready` handler; this should be deferred before either is treated as deploy-safe.
- `creality_cfs.py` and `serial_485.py` must not both own `/dev/ttyS5` on the Hi; pick one bus owner per host.
- `prtouch_v3.py` is validated offline only; it is unproven on hardware and should be run only as a supervised shakedown.

### License and provenance

- All replacement modules are GPL-3.0-or-later, clean-room reimplementations written from observed behavior and reverse-engineered protocol, never from Creality's source. Creality lists the original wrappers under GPL-3.0 in `CrealityOfficial/Hi_Klipper` but has not provided the corresponding source; a source request was submitted twice. See `NOTICES.md`.
