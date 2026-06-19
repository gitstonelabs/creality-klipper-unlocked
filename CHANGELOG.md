# Changelog

All notable changes to creality-klipper-unlocked. This is a local repository and is not published.

The format follows Keep a Changelog. Maturity ladder: stub, scaffold, source-drafted, beta, release.

## [Unreleased]

### Added

- **`extras/prtouch_v3.py` (beta, hardware-validated): complete open reimplementation of the proprietary ProTouch v3 strain-gauge probe.** Stock-equivalent on the live Hi for NOZZLE_CLEAR, G28, and ZHOME. Five behavioral layers, each reverse-engineered from Creality's own readable `.pyc` (recovered from a CFS-C OTA) and confirmed on hardware: the ZHOME re-probe agreement loop (was a stub), the per-touch contact-pin de-assert in `probe_finish`, the arm and settle relocated to `probe_prepare` off the homing hot path, the `bst_cnt` per-contact validity gate that filters the firmware contact-pin release latch the way stock does (`g28_retry_okthr=3` confirmed on the wire), and the re-zero/lift gated on a valid descent so the agreement loop converges to zero. NOZZLE_CLEAR completes clean with no key22/key21/retry-exhaust.

### Changed

- **`extras/box.py`: CFS box func-code comments upgraded from CANDIDATE to WIRE-CONFIRMED** for the four data/sensor codes that diverge from the readable CAN-build binary (`0x02` slot-material, `0x05` cut-state, `0x08` hardware-status, `0x0c` buffer-state), CRC-verified on the live Hi RS-485 wire (2026-06-09). The CAN binary uses different numbers for these, so the Hi values must not be cross-used. No func-code value changed. See `reverse-engineering/captures/cfs-re/cfs_func_code_map_2026-06-09.md`.
- **`extras/motor_control.py`: `[motor_control] push` now defaults ON (was off).** The 2026-06-18 stock-HW capture (`reverse-engineering/captures/motor-re/stock_cal_20260618`) wire-validated the FOC param idx-to-name map against both live servos: X at `0x81` and the RMA-replaced, now-live Y at `0x82` (139/139 RX frames CRC-OK, all 11 Y param indices echo-matching the cfg). The port now re-pushes the validated FOC tune at ready like stock, writing only params that differ from the servo's current value (set `push:0` to keep the flashed tune). Header updated: Y is no longer a dead chip / S42C substitute but the live validated stock servo; the tolerate-missing-motor design, physical-endstop homing, and the closed-loop stall-endstop no-op are all retained.

### Security

- **`docs/protocol/README.md`: replaced the real CFS box device ID in the `CMD_SET_SLAVE_ADDR` wire example with a synthetic ID** (`00112233445566778899aabb`), CRC recomputed so the example stays a valid frame. Removes a per-unit identifier before publish.

### Fixed

- **CFS `0xa2` ONLINE_CHECK heartbeat never starts (auto_addr initial-set stall)** (cre-klipper-bug-hunter, 2026-06-08; root cause pinned in `reverse-engineering/captures/cfs-re/auto_addr_0xa2_rootcause_2026-06-08.md`). After the `auto_addr:start` emit fix (above) unblocked the enroll (`0xa1`/`0xa3` ran, box mapped at `0x01`), the `0xa2` unicast heartbeat was still `0` the entire session. Root cause: the `0xa2` is emitted only by `_online_check`, which runs only inside `_process_loop`, which is started only by `_on_set_finished` on `auto_addr:set_finished`, which `_process_initial_set` sends only at its very end after walking every table. On this Hi only one box is present (MB slot `0x01`; `0x02-0x04` empty) and the CLM motors (`0x81-0x84`, the S42C) are silent on RS485, so `_get_addr_table`/`_set_addr_table` never reached `online_n == size` and `_process_initial_set` never completed -> `set_finished` never fired -> `_process_loop` (the heartbeat) never started. The protocol (`0xa0`/`0xa1`/`0xa2`/`0xa3`/frame format) is unchanged; only the retry/completion logic that blocked on absent/silent slots was fixed.
  - **`extras/auto_addr.py` `_get_addr_table` (~L630) and `_set_addr_table` (~L664)**: added bail-on-no-progress. Each tracks the online count across retry passes (baseline = slots already online) and returns as soon as a full pass yields no new online progress, instead of looping `MAX_GET_TIMES`/`MAX_SET_TIMES` on absent/silent slots. The existing success early-return (`online_n == size` / `valid_n == mapped_cnt`) is preserved for the all-present case, and `MAX_GET_TIMES`/`MAX_SET_TIMES` remain the hard upper bound. The present box answers on pass 1 and is mapped before any bail, so the `0xa3` -> `mapped=1` path is intact. Revert: restore the two methods from `*.bak_prefix_de8cf25d_*`.
  - **`extras/auto_addr.py` `_process_initial_set` (~L756)**: each table's `_set_addr_table`/`_get_addr_table` is now wrapped in `try/except` (logs and continues), and `send_event('auto_addr:set_finished')` is sent unconditionally after the loop. The heartbeat starting is the invariant; the upfront set is best-effort. A silent table or a per-table exception can no longer prevent `_process_loop` from starting. Addressing protocol unchanged; the `get_addr_table` call is not removed. Revert: as above.
  - **Verification:** offline only. `py_compile` OK on both synced copies (`repos/creality-klipper-unlocked/extras/auto_addr.py` and `reverse-engineering/proprietary-replacements/auto_addr.py`, byte-identical, md5 `C5E6F06DA2DC2D75ADB79F006356C700`, Python 3.9.13). Exec smoke test (`reverse-engineering/captures/cfs-re/_smoke_auto_addr_bailfix.py`) passes 4 scenarios: partial bus (box `0x01` answers, rest silent) -> `_process_initial_set` returns, `set_finished` fired once, `_process_loop` registered, box `0x01` mapped+online, silent CLM `0x81` polled 1x (bailed); all-present -> `online_n == size` early-return, each slot polled 1x; all-silent -> still fires `set_finished`+registers loop, bails after 1 pass; per-table step raising -> exception swallowed, `set_finished` still fires, loop still registered. NOT hardware-validated -- hardware success criterion (next, on re-deploy) is tap `0xa2` recurring ~1s + `PRINT_ADDR_TABLE` slot[0] `online=1 lost=0` + box advancing toward `0x1a20` LOADED. The SECONDARY printer.cfg autosave corruption (dropped `mb_addr_table_uniids` / `bed_mesh default`) is a separate config-hygiene fix, out of scope here.
- **CFS not connecting on the open stack** (cre-klipper-bug-hunter, 2026-06-08; root cause in `reverse-engineering/captures/cfs-re/cfs_open_notconnecting_diagnosis_2026-06-08.md`). The CFS answered briefly at boot then dropped off the bus and never reached LOADED. Root cause: with `[motor_control] switch:1`, `auto_addr.py` registers `_on_auto_addr_start` on the event `auto_addr:start` (not `klippy:ready`). The stock `motor_control_wrapper.so` emits `send_event('auto_addr:start')` once ready; the open `motor_control.py` dropped that emission, so the whole auto_addr enroll (`0xa3`) + `~1s` `0xa1`/`0xa2` heartbeat never ran and the box de-enrolled.
  - **`extras/motor_control.py`** (PRIMARY): `_do_ready_io` now calls `self.printer.send_event('auto_addr:start')` immediately after setting `self.is_ready = True`. Safe inline: `auto_addr._on_auto_addr_start` is a pure kickoff (binds serial + `reactor.register_callback`, returns); the blocking enroll runs in a later reactor dispatch, so the motor probe and the addressing enroll do not stack. One-shot: `_do_ready_io` is gated by `_ready_io_started`, so the emit fires exactly once. Revert: delete the single `send_event` line.
  - **`extras/box.py`** (SECONDARY): added `_connect_init(addr)`, called from `_deferred_probe` for each box that answers `get_box_state`. It replays the wire-faithful stock connect-init burst (`0x04 0001` enter-feed, `0x0d 0001`, `0x14` version, `0x08 00` hw-status, `0x0d 0f01`, `0x0d 0f02`) verified against `cfs_bus_tap_boot_2026-06-08.log` t=2215-2220, which advances the box state word `0x1a1f` (feeding) -> `0x1a20` (loaded). Silent-CFS tolerant (no crash, no init frames when the box does not answer); no heartbeat timer added to box.py (the heartbeat is auto_addr's job). Revert: delete `_connect_init` and its call in `_deferred_probe`.
  - **Verification:** offline only. `py_compile` OK on all copies (Python 3.9.13); AST + exec smoke test passes (motor_control emits `auto_addr:start` exactly once and is one-shot across re-entry; box `_connect_init` emits the exact 6-frame burst when the box answers and sends nothing on a silent bus; no regression to `set_motor_pin`, `_register`, choreography handlers, func codes, or boot-safe ready handlers). NOT hardware-validated -- to be re-deployed and retried on the live Hi next.

### Work in progress (next)

- **CFS open stack (`box.py` choreography + `auto_addr.py` + `motor_control.py`): offline-verified, hardware-pending.** The connect and deploy-safety fixes (below) and the box tool-change choreography are reverted/stashed on the printer (stock CFS is live). A cross-check against the readable `box_control.pyc` flagged three items for the next pass: the `0x0f` feeder-motor RELEASE at change completion is missing from both the port and the `box.cfg` macros (highest priority), the load is open-loop where stock interleaves wheel/buffer feed checks, and the form-tip retract before the cut is absent (likely moot on the Hi mechanical cut, unverified). See `reverse-engineering/agent-findings/box_choreography_crosscheck_2026-06-09.md` and `NEXT_ACTIONS_2026-06-10.md`.

### Verified

- **Current against stock Hi_Klipper V1.1.0.50** (released 2025-11-07; diffed 2026-06-17). The published OTA and the IMAGEWTY recovery image for V1.1.0.50 were extracted and compared to this fork. Creality's own open modules (`auto_addr`, `external_material`, `io_remap`, `base_info`) are byte-identical, and all six `.cpython-39.so` wrapper blobs are MD5-unchanged from the baseline these ports were built against. No new module and no newly-readable func code appeared. The open ports track the latest stock release; there is no upstream drift to chase.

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
