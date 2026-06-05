# NOTICES

This file records the license provenance of every module in this repository, names the Creality binaries each module replaces, and states the method used to write the replacements. It exists because the upstream license terms were not honored, and a downstream user is entitled to know exactly what they are running and where it came from.

## The GPL-3.0 facts

Creality ships part of the Creality Hi Klipper logic as compiled CPython extension modules: files named `*_wrapper.cpython-39.so`, distributed in `CrealityOfficial/Hi_Klipper`. Those modules are licensed GPL-3.0. The GPL-3.0 grant requires the corresponding source for everything conveyed as a binary. For five of them the corresponding source has not been provided.

The corresponding source was requested from Creality twice. As of 2026-06-05 it has not been published.

A compiled CPython module is object code. Distributing it under GPL-3.0 without the matching `.py` source is a distribution of object code without corresponding source. The license text is unambiguous: GPL-3.0 Section 6 conditions the right to convey object code on conveying the Corresponding Source. No source, no grant. The binaries on the printer are evidence, the GPL-3.0 LICENSE Creality placed beside them is the obligation, and the gap between the two is the violation.

## What this repository is

The five genuinely closed modules here are clean-room reimplementations. They were written from observed runtime behavior, from RS485 captures taken off the live bus, and from the protocol decode work recorded on the project bus. They were not written from Creality's source, because Creality's source for those compiled modules does not exist in public. None of the code here was copied or decompiled from a `.so` and pasted back into Python. The method is behavioral specification in, Python out.

Several other modules were already open on the device: Creality shipped their `.py` source next to the `.so`, or never compiled them at all. Those are a different provenance claim and are listed separately below.

## Module-by-module provenance

### Replaces a compiled `.so` (no source published by Creality)

| Module here | Creality binary it replaces | Method |
|---|---|---|
| `extras/prtouch_v3.py` | `prtouch_v3_wrapper.cpython-39.so` | Clean-room from the RS485 + MCU command decode and the strain-gauge buffer-compression analysis on the bus. The `calc_z` contact solve was checked byte-for-byte against 90 stock probe touches with the offline validation harness. No source on device. |
| `extras/serial_485.py` | `serial_485_wrapper.cpython-39.so` | Clean-room. The API contract, frame format, and CRC were recovered from the on-device pure-Python consumer `auto_addr_wrapper.py`, from live `klippy.log` frames, and from `.so` strings. The transport itself is original code. |
| `extras/motor_control.py` | `motor_control_wrapper.cpython-39.so` | Clean-room from a live X-motor `motor_init` log, the on-device `auto_addr_wrapper.py` transport, and the 52-parameter FOC protocol decode. No source on device. |
| `extras/box.py` | `box_wrapper.cpython-39.so` (`MultiColorMeterialBoxWrapper`) | Clean-room from CFS RS485 captures and the decoded command set in `creality_cfs.py`. No source on device. |
| `extras/filament_rack.py` | `filament_rack_wrapper.cpython-39.so` | Intentional stub. The G-code surface was read from `.so` strings; the orchestration is reimplemented as no-ops so Klipper boots without the binary. No source on device. |

`prtouch_v2_wrapper.cpython-39.so` is closed on the Hi, but its source is public: Creality shipped `prtouch_v2_wrapper.py` and `prtouch_v1_wrapper.py` as open Python in `CrealityOfficial/K1_Series_Klipper/klippy/extras`, so prtouch v1 and v2 are not withheld-source modules, and v2 is unused on the Hi regardless. Cross-checked across Creality's models, the five modules above are compiled `.so` with no `.py` source in the Hi tree, in `K1_Series_Klipper`, or in `K2_Series_Klipper`, where Creality recompiled even prtouch v1 and v2 back into blobs. The K2's identical compiled-without-source release of `box_wrapper` and `serial_485_wrapper` is a publicly documented GPLv3 violation.

### Already open on the device (Creality shipped the source)

| Module here | On-device original | Attribution |
|---|---|---|
| `extras/io_remap.py` | Plain GPL-3.0 Python, never a `.so` | Creality's own already-open code, included close to verbatim for a complete stack. Attributed to Creality and `CrealityOfficial/Hi_Klipper`. This is the one module here that is substantially Creality's authorship. |
| `extras/auto_addr.py` | `auto_addr_wrapper.py` (on device) | From-scratch GPL-3.0 reimplementation, cross-checked against the on-device `auto_addr_wrapper.py`. Timing constants are derived from `Hi_Klipper/klippy/extras/auto_addr_wrapper.py` and that file is cited at the point of use. Attributed in part to Creality and `CrealityOfficial/Hi_Klipper`. |
| `extras/external_material.py` | `external_material_wrapper.py` (on device) | From-scratch GPL-3.0 reimplementation cross-checked against the small on-device pure-Python file. Creality did not withhold this one. |
| `extras/steer.py` | `steer_wrapper.py` (the full `SteerWrapper` class, on device) | Creality shipped the complete source for steer as `steer_wrapper.py`; the `.so` was only its Cython build, so steer was never source-withheld. This `steer.py` is a from-scratch reimplementation that reorganized and bug-fixed that open code. Derived-and-cleaned from Creality's open `.py`, attributed in part to Creality. |

### Bundled feature-parallel copy

| Module here | Canonical home | Note |
|---|---|---|
| `extras/creality_cfs.py` | `gitstonelabs/creality-cfs-klipper` (already public) | This is a bundled copy kept feature-parallel with the standalone public repo. Same clean-room CFS RS485 decode. The standalone repo is the upstream of record for this module. |

## Provenance risk flags

These are the places where a reviewer should look hardest before publication, stated plainly so nobody has to find them by surprise.

1. **`io_remap.py` is Creality's code, not a reimplementation.** It is included close to verbatim because it was already open GPL-3.0 Python on the device and a complete stack needs it. It still carries Creality's original Chinese inline comments. This is fine under GPL-3.0 with attribution, and it is attributed, but it is the one file here whose copyright is substantially Creality's. It must keep its attribution and must not be relicensed.

2. **`steer.py` reimplements an already-open Creality module.** Creality shipped the complete source for steer as `steer_wrapper.py` (the full `SteerWrapper` class with the RS485 protocol and the G-code surface); the `.so` was only its Cython build, so steer was never source-withheld. This `steer.py` reorganized, documented, and bug-fixed that open code (the `disable_heart_process` enable-flag bug, the `is_shutdown` use-before-assignment, the `LENGTH_ERR` state-table extension). Because it derives from Creality's open `.py`, treat it as derived-and-cleaned, not clean-room-from-wire, and keep the attribution.

3. **`auto_addr.py` derives timing constants from `Hi_Klipper/auto_addr_wrapper.py`.** Constants and protocol facts are not copyrightable expression, and the file is a from-scratch rewrite with type hints, English comments, a fixed variable-shadowing bug, and loosened coupling to the `box` module. The risk is low. The citation stays so the lineage is honest.

4. **`box.py` line 168 stores a not-yet-ported choreography "verbatim."** The header comment uses the word "verbatim" for a sequence kept as a placeholder. Before publication, confirm that what is stored there is decoded protocol data, not a copied source fragment. If it is data, the wording should be tightened; if it is anything lifted from a `.so` decompile, it must be rewritten from the spec.

5. **`creality_cfs.py` is a bundled copy of a public repo.** Keep it feature-parallel with `creality-cfs-klipper` rather than letting the two diverge. The standalone repo is the upstream; this copy should not become a second source of truth.

## What a user is entitled to

If you run a stock Creality Hi, you can replace the compiled `.so` wrappers with the open modules here and keep the printer's stock features working, with source you can read and modify. If you run mainline Klipper on a Jetson, a Pi, a BTT board, or another mainboard over a USB-RS485 adapter, the same modules run there. Either way you hold the corresponding source, which is the thing the GPL-3.0 was supposed to guarantee and which Creality did not deliver for the five closed modules.

## License

Every file in this repository is GPL-3.0-or-later, matching the license Creality placed on the binaries and matching the Klipper project. See `LICENSE`. Where a module is in part Creality's authorship, that is recorded above and in the module header.
