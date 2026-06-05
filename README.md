# creality-klipper-unlocked

The complete set of Creality Hi Klipper extra modules, with the proprietary `*.cpython-39.so` wrappers rewritten as open GPL-3.0 Python. Stock Creality Hi hardware runs the printer's Klipper stack without the locked binaries, and the same modules run on mainline Klipper on non-Creality hosts and boards (Jetson, Raspberry Pi, BigTreeTech or other mainboards) over a USB-RS485 adapter.

Creality ships the Hi Klipper logic as compiled `*.cpython-39.so` wrappers and lists them under GPL-3.0 in `CrealityOfficial/Hi_Klipper`, but has not published the corresponding source. The modules here are a clean-room reimplementation, written from observed behavior and reverse-engineered protocol, never from Creality's source. See `NOTICES.md`.

## What this is

Each module in `extras/` is named to match its Klipper `[section]`, so it loads in place of the stock binary with no loader changes. The RS485 modules share one transport (`serial_485`), one frame format (`0xF7` head, CRC-8 poly `0x07` init `0x00`), and the same address map the stock stack uses.

This repo is feature-parallel with the standalone `creality-cfs-klipper` repo on both Creality and non-Creality hardware. The CFS driver here is a bundled copy that tracks that upstream.

## Modules

Maturity ladder: stub, scaffold, source-drafted, beta, release. "Tested on stock" means observed working on a stock Creality Hi; it is not the same as a full hardware verification of every path. Read each module header in `extras/` for the detail behind the rating. `docs/STATUS.md` is the full matrix.

| Module | Klipper section | Replaces | Maturity | Notes |
|---|---|---|---|---|
| `serial_485.py` | `[serial_485 serial485]` | `serial_485_wrapper.cpython-39.so` | beta | RS485 half-duplex transport (`0xF7` frame, CRC-8). The foundation every other RS485 module uses. Architecture-correct; DE/RE direction unconfirmed on bench. |
| `creality_cfs.py` | `[creality_cfs]` | (CFS driver) | beta | CFS multi-material filament system. Tested on stock. Bundled copy of the `creality-cfs-klipper` upstream; the two stay feature-parallel. |
| `prtouch_v3.py` | `[prtouch_v3]` | `prtouch_v3_wrapper.cpython-39.so` | source-drafted (pre-alpha) | Strain-gauge nozzle probe. Contact-solve math byte-exact against stock touches and buffer compression cracked; untested on hardware, pending a supervised probe shakedown. Being finalized in a separate pass; may not be present in `extras/` yet. |
| `motor_control.py` | `[motor_control]` | `motor_control_wrapper.cpython-39.so` | pre-alpha | X/Y closed-loop FOC servo manager over the `0xF7` bus; 52-param FOC protocol decoded. Scoped to a repaired printer (one servo swapped to STEP/DIR). Known issue: ready-time bus I/O should be deferred. Does not yet implement servo provision/flash. |
| `box.py` | `[box]` | `box_wrapper.cpython-39.so` | pre-alpha | CFS box control over the shared RS485 transport; 7 commands wired, the rest registered as stubs. Known issue: ready-time bus I/O should be deferred. |
| `steer.py` | `[steer]` | already open in Creality's tree | source-drafted | CFS camera/steer module (addr `0x41`, GET_STATE `0x0A` heartbeat). Steer was not a withheld blob: Creality shipped the full `steer_wrapper.py` source, so this is a from-scratch reimplementation of an open module, not a deblob. |
| `filament_rack.py` | `[filament_rack]` | `filament_rack_wrapper.cpython-39.so` | alpha (stub) | Filament rack / RFID flush orchestration. Intentional no-op so Klipper boots and `FILAMENT_RACK_*` commands resolve without the hardware. |
| `external_material.py` | `[external_material]` | (RFID reader) | stub | External-material / RFID reader (addr `0x11`). |
| `auto_addr.py` | `[auto_addr]` | (auto-addressing) | source-drafted | RS485 device auto-addressing. |
| `io_remap.py` | `[io_remap]` | (none) | as-shipped | GPIO pin-remap helper used for X contact-homing. This was never a `.so`: it is Creality's already-open GPL Python, included verbatim for a complete stack and attributed to Creality / `CrealityOfficial/Hi_Klipper`. |

Honest status: `serial_485` and `creality_cfs` are the deployable core. `prtouch_v3` is byte-validated offline but unproven on hardware. `motor_control` and `box` carry a known ready-handler bus-I/O issue and are not deploy-safe until that I/O is deferred. The rest are stubs or source drafts. Nothing here is a release.

## Hardware

The reference is a stock Creality Hi (F018). The modules also run on mainline Klipper on non-Creality hosts and boards over a USB-RS485 adapter, since the RS485 stack does not depend on Creality's host services. Per-model notes: the Hi is the tested target; K1 and K2 share the CFS protocol and SoC family but differ elsewhere, so treat them as untested here.

## Relationship to creality-cfs-klipper

`creality-cfs-klipper` is the standalone, already-public CFS driver. The `creality_cfs.py` in this repo is a bundled copy kept feature-parallel with it. Do not load `creality_cfs.py` and `serial_485.py` as two owners of the same `/dev/ttyS5` on the Hi; pick one bus owner per host.

## Install

See `INSTALL.md`. In short: copy the `extras/*.py` you need into Klipper's `klippy/extras/`, move the matching stock `*.cpython-39.so` aside, and add the matching config sections. On a non-Creality host, point `serial_485` at your USB-RS485 device.

## GPL

These modules replace GPL-3.0 binaries whose source Creality has not provided. The reimplementation is clean-room. The full writeup, the affected wrappers, and the source-request record are in `NOTICES.md`.
