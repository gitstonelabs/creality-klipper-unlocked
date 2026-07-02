<!-- LOCAL-ONLY working doc. Printer IP scrubbed to <printer-ip-redacted>; the real value lives in the vault ledger. Commands use the `hi` ssh alias, so they work as-is. Do not publish without a full sanitization pass. -->

# Finish-on-Stock Plan: Prove and Publish the Open .so-Replacement Klipper Ports

Target: Creality Hi, daily-driver printer. Host alias `hi` = root@<printer-ip-redacted>. Every command runs from the workstation as `wsl bash -c "ssh hi '...'"`. Repo of open ports: `C:\Users\RogerWirkus\Documents\gitstonelabs\repos\creality-klipper-unlocked\extras\`.

## 1. Goal and Current State

Goal: finish and prove the open Python replacements for Creality's proprietary `.cpython-39.so` Klipper extras on the STOCK Hi, with logged evidence, then publish the repo once each module clears its honest maturity gate and the owner signs off.

Live baseline confirmed on the printer 2026-06-19, and re-verified against the on-disk repo this run:

- `prtouch_v3` is ALREADY the open verified-on-hardware build. Live md5 `87af6d82176c05a7dc23088f0cecb44f`, with `prtouch_v3.py.stock_bak` preserved on the printer. The repo copy matches that md5. This is the one module that already clears the full publish gate.
- `serial_485`, `box`, `motor_control`, `auto_addr`, `filament_rack` are STOCK on the printer: thin-loader `.py` files (121 to 129 bytes) plus their `_wrapper.cpython-39.so` binaries, all in `/usr/share/klipper/klippy/extras/`.
- `steer` is open already; its peripheral (AI camera) is ABSENT on this unit.
- All config sections are already live via includes. `[include box.cfg]` carries `[serial_485 serial485]`, `[auto_addr]`, `[box]`, `[filament_rack]`; `[include motor_control.cfg]` carries `[motor_control]`; `[prtouch_v3]` is inline. THEREFORE no `printer.cfg` or cfg-section edits are needed for any swap. The open `.py` reads the same sections the stock `.so` reads.

On-disk repo checksums verified this run: `box.py` = bb147f0f, `motor_control.py` = 509e86d8, `serial_485.py` = 9930ee28, `auto_addr.py` = c5fbb233, `steer.py` = 517a861e, `prtouch_v3.py` = 87af6d82. The `motor_control_wrapper.contract-diff.md` (dated 2026-06-05) is STALE: the on-disk `motor_control.py` already has the deferred `_do_ready_io` ready handler (no boot blocker), plus `ZDOWN_FORCE_STOP`, `TRANSPARENT_SEND`, and `get_status` all present. Trust the code, not that diff.

Honest readiness, not aspiration:

- prtouch_v3: verified-on-hardware. 2026-06-20 the BED_MESH_CALIBRATE-from-print breadth item CLOSED (a full multi-point mesh ran inside a completed single-color print). Only remaining breadth item = a tap-free finished MULTI-COLOR print (waits on box). Publish-ready.
- serial_485: verified-on-hardware FOR THE SINGLE-COLOR EXTERNAL-SPOOL PRINT PATH. 2026-06-20 it carried the full open stack (auto_addr + motor_control X/Y + prtouch) through a COMPLETED single-color external-spool print as the sole /dev/ttyS5 owner, Timer-too-close=0. The (addr,cmd) correlation fix (staged #3 build md5 30f61ec0, NOT deployed for this print) is still the gate for HEAVY multi-consumer use — the print ran it single-owner, so that path is bench-pending.
- motor_control: deliberate single-printer re-architecture for THIS unit (X = RS485 FOC servo at 0x81, Y = RMA-replaced STOCK RS485 FOC servo at 0x82; both are closed-loop FOC servos on the shared bus — Y is NOT a BTT S42C on STEP/DIR). Boot blocker fixed. As of 2026-06-20 the open module drove X+Y through a COMPLETED single-color print under load (post-home protection x/y OK, key798=0) = verified-on-hardware for that path. Residual to fully close §3.5: MOTOR_READ_ADDR + ZDOWN_FORCE_STOP sub-checks (the home + protection + print-under-load core path is proven).
- auto_addr: verified-on-hardware FOR THE SINGLE-COLOR EXTERNAL-SPOOL PRINT PATH. 2026-06-20 it enrolled the box and sustained the 0xa2 heartbeat through a COMPLETED single-color print, with the REQUIRED enable_clm:False default (the CLM pool 0x81-0x84 otherwise collides with the X FOC servo). Multi-box enrollment still unexercised (one box). key298 boot-brick history must stay fixed (JSON-file persistence).
- steer: near-faithful from-device-source port; peripheral (AI camera) absent on this unit.
- box: pre-alpha. ~234 of the binary's 256 methods are MISSING by design. 29 command handlers are live but offline-unverified. This is the single biggest completion item.

## 2. The Reversible .py-extras Deploy-and-Revert Procedure

This is a reversible swap in the running rootfs, NOT an A/B image flash, so the no-rollback rule does not apply. Mechanism per module (example `box`): Klipper loads `extras/box.py`; the stock 129-byte `box.py` is a thin loader that imports `box_wrapper.cpython-39.so`. To go OPEN: replace `box.py` with the open file AND rename the `.so` aside so the open file's own classes load instead of the binary. To revert: restore the stock `box.py` and rename the `.so` back.

### STEP 0 - One-time full backup (do once, before any swap)

```
wsl bash -c "ssh hi 'D=/mnt/UDISK/open-deploy-backup-2026-06-19; mkdir -p $D; cd /usr/share/klipper/klippy/extras; cp -a serial_485.py box.py motor_control.py auto_addr.py filament_rack.py serial_485_wrapper.cpython-39.so box_wrapper.cpython-39.so motor_control_wrapper.cpython-39.so filament_rack_wrapper.cpython-39.so $D/; cp -a /mnt/UDISK/printer_data/config/printer.cfg /mnt/UDISK/printer_data/config/box.cfg /mnt/UDISK/printer_data/config/motor_control.cfg $D/; md5sum $D/* > $D/MANIFEST.md5; sync; ls -la $D'"
```

Backs up the four stock thin-loaders, their four `.so`, and the three cfg files. prtouch already has `prtouch_v3.py.stock_bak`. Verify `MANIFEST.md5` exists before proceeding.

### STEP 1 - Stage the open .py from the workstation (push, do not edit in place)

For each module M in {serial_485, motor_control, box, auto_addr}, copy from the repo through WSL so no CRLF is introduced, into a staging dir, NOT into `extras/` yet:

```
cp "C:/Users/RogerWirkus/Documents/gitstonelabs/repos/creality-klipper-unlocked/extras/serial_485.py" /tmp/
scp /tmp/serial_485.py hi:/mnt/UDISK/open-stage/
```

Name mapping is 1:1 (open `serial_485.py` replaces stock `serial_485.py`, etc.). Stage ALL of them first.

### STEP 2 - Swap ONE module (template; one at a time, foundation-first)

Example, serial_485:

```
wsl bash -c "ssh hi 'cd /usr/share/klipper/klippy/extras; cp serial_485_wrapper.cpython-39.so /mnt/UDISK/open-deploy-backup-2026-06-19/serial_485_wrapper.cpython-39.so.LIVE 2>/dev/null; mv serial_485_wrapper.cpython-39.so serial_485_wrapper.cpython-39.so.OFF; cp /mnt/UDISK/open-stage/serial_485.py ./serial_485.py; rm -f serial_485.pyc serial_485_wrapper.pyc; rm -rf __pycache__/serial_485* __pycache__/serial_485_wrapper*; sync'"
```

The `mv ...so -> ...so.OFF` rename is what forces the open `.py` to load instead of the binary; it is fully reversible. Repeat the identical template for motor_control, then box, then auto_addr, each as its own swap+restart+shakedown cycle, never all at once. auto_addr has no `.so`, so its swap is just the `.py` copy plus pyc cleanup.

### STEP 3 - Restart Klipper (service restart, NOT a socket FIRMWARE_RESTART)

```
wsl bash -c "ssh hi '/etc/init.d/klipper restart'"
```

None of serial_485 / box / motor_control / auto_addr change the MCU oid layout (they are host-side RS485 transport/app modules, no `add_config_cmd` to the GD32 MCUs), so a single service restart reaches ready. The prtouch oid-CRC-reflash + key298 double-restart cascade does NOT apply to these four. A socket FIRMWARE_RESTART leaves the GD32 MCUs unenumerated; never use it. If a restart ever leaves the rpi linux MCU shutdown-latched (key298), run `/etc/init.d/klipper restart` a second time to relaunch klipper_mcu and clear the latch.

### STEP 4 - Watch klippy.log and confirm READY via the firer

```
wsl bash -c "ssh hi 'tail -n 120 /mnt/UDISK/printer_data/logs/klippy.log | grep -iE \"Traceback|ReactorError|Unknown command|shutdown|Config error|key[0-9]|error\"'"
wsl bash -c "ssh hi 'python3 /mnt/UDISK/fire_gcode.py \"M115\"'"
```

The UDS is ETX-framed, so raw `nc` returns nothing; always use the firer. PASS = state ready, no Traceback/ReactorError in the boot slice.

### One-line revert (per module; reverses STEP 2)

```
wsl bash -c "ssh hi 'cd /usr/share/klipper/klippy/extras && cp /mnt/UDISK/open-deploy-backup-2026-06-19/serial_485.py ./serial_485.py && mv serial_485_wrapper.cpython-39.so.OFF serial_485_wrapper.cpython-39.so && rm -f serial_485.pyc; rm -rf __pycache__/serial_485*; sync && /etc/init.d/klipper restart'"
```

Identical per module (use `box*`, `motor_control*`, `auto_addr`). auto_addr has no `.so`, so its revert is just `cp backup/auto_addr.py ./ && restart`. A swap that does not reach ready gets the one-line revert immediately, not a debug-in-place.

### Full revert to all-stock (everything including prtouch)

```
wsl bash -c "ssh hi 'cd /usr/share/klipper/klippy/extras; B=/mnt/UDISK/open-deploy-backup-2026-06-19; for m in serial_485 box motor_control auto_addr filament_rack; do cp $B/$m.py ./$m.py; done; for s in serial_485_wrapper box_wrapper motor_control_wrapper filament_rack_wrapper; do [ -f $s.cpython-39.so.OFF ] && mv $s.cpython-39.so.OFF $s.cpython-39.so; done; cp prtouch_v3.py.stock_bak prtouch_v3.py; rm -f *.pyc; rm -rf __pycache__; sync'"
```

Then `/etc/init.d/klipper restart` TWICE. Reverting prtouch changes the oid layout, which triggers a GD32 CRC reflash plus a one-time key298 on restart 1; restart 2 clears it to stable ready. Reverting prtouch is the ONLY revert that needs the double-restart.

## 3. Shakedown Sequence with Per-Module Scripts and Pass/Fail

> **MILESTONE 2026-06-20 (supersedes the §3.2/§3.3/§3.5 G28 PASS stamps with a STRONGER proof): a COMPLETE single-color external-spool print FINISHED CLEANLY on the stock Hi with open serial_485 + open auto_addr (enable_clm=False) + open motor_control + open prtouch_v3 (md5 87af6d82) all loaded. Box was the STOCK binary.** klippy.log: `Finished SD card print` / `Exiting SD card print (position 59454)`; bed_mesh faded at Z 50.4251 (~50mm object); end-gcode ran (`M220 S100`/`M221 S100`/`BOX_ENABLE_CFS_PRINT ENABLE=1`). Exercised: G28, a full multi-point BED_MESH_CALIBRATE (every point converged — else key_g28_retry would abort the mesh), post-home `MOTOR_CHECK_PROTECTION_AFTER_HOME` x(0x81) OK + y(0x82) OK, and sustained printing under load. 2000-line fault sweep: Timer-too-close=0, key_g28_retry=0, key798/key60/ReactorError/Shutdown/exceeding=0. A 0xa1 GET_SLAVE_INFO repeated ~every 11s ("get response or timeout" = the known two-owner /dev/ttyS5 CFS noise from the still-stock box.so + CFS online) and did NOT hitch the print. **A complete print is the strong proof: serial_485 / motor_control / auto_addr are now verified-on-hardware FOR THE SINGLE-COLOR EXTERNAL-SPOOL PRINT PATH.** Caveats: box choreography / multi-color uncovered (box stock); serial_485 heavy-multi-consumer (addr,cmd) correlation bench-pending (it ran sole-owner here). The next and LAST .so-replacement hardware gate is the box BOX_CHANGE_TOOL supervised tool-change test (§3.4 + a new tool-change run), which requires deploying the open box.py (md5 131328b8) to the printer — currently stock.

Order is foundation-first, one module per swap+restart+shakedown cycle: prtouch baseline -> serial_485 (transport) -> auto_addr (addressing) -> box (app) -> motor_control (motion). Rationale: every CFS/motor module rides serial_485, so a transport fault masquerades as a consumer fault. Building bottom-up means each shakedown exercises exactly one new layer, so a failure localizes to the module just swapped.

### 3.1 prtouch_v3 (baseline re-confirm, NO swap)

Steps:
1. Confirm live build: `ssh hi 'md5sum /usr/share/klipper/klippy/extras/prtouch_v3.py'` -> expect `87af6d82176c05a7dc23088f0cecb44f`.
2. Confirm ready, no boot faults: `ssh hi 'tail -n 80 .../klippy.log | grep -iE "Traceback|key22|key21|key6|key298|Timer too close|shutdown"'` -> expect empty.
3. Bed CLEAR, operator watching. Fire one supervised `NOZ_CLEAR`: `ssh hi 'python3 /mnt/UDISK/fire_gcode.py "NOZ_CLEAR"'`.
4. Watch the log for the convergence signature (prozs avg toward ~0.000 below zthr 0.5, loop breaks at reprobe ~7 not 20, verify probe at 128,266 lands z near -2.87 to -2.92).

PASS: `NOZ_CLEAR` returns `{"result":{}}` in ~3 to 4 min; klippy.log shows key22=0, key21=0, key_g28_retry=0, no `Timer too close`; verify probe contacts genuine bed near z=-2.87 to -2.92.
FAIL: any key22/key21/key_g28_retry > 0, loop exhausts to reprobe 20, verify probe runs to the z=-5 floor, or `NOZ_CLEAR` raises. Treat as a regression vs the committed GREEN build and STOP. prtouch is the baseline; if it fails, do not proceed to the other swaps.

**OPERATIONAL GOTCHA — distinguish a nozzle ooze/blob from a port fault (confirmed 2026-06-20):** a G28/NOZ_CLEAR that fails with the convergence loop showing a POSITIVE ~1mm prozs offset (prozs ~+0.957, avg ~0.638 > g28_retry_zthr 0.5) AND many genuine-looking touches rejected with chps ABOVE prth_max_chps (8) is NOT a prtouch/probe defect — it is a NOZZLE OOZE/BLOB on the tip (seen here after a multi-color tool-change test left residue). The blob makes the load-cell contact early and noisy. Clean the nozzle and re-home; do not chase it as a port regression. A genuine prtouch fault shows the convergence going the OTHER way (floor escapes to z=-5, NEGATIVE plateau) or the structural key22/key21 signatures above, not a positive offset with high-force rejections.

### 3.2 serial_485 (transport, swapped first) — PASS 2026-06-20

**RESULT 2026-06-20: PASS.** The open serial_485 was the sole host owner of `/dev/ttyS5` and carried the full open stack concurrently — auto_addr enroll + motor_control X(0x81)+Y(0x82) FOC servo I/O + prtouch homing — through a completed G28 with NO contention/no-response error. klippy reached ready, no Traceback/ReactorError, ttyS5 opened cleanly. Concrete round-trip proof came from the auto_addr enroll (§3.3) on the same bus. Note: in this milestone serial_485 was run TOGETHER with the open consumers (not the mixed open-transport + stock-app bench case the steps below describe), so the "CFS drops offline" caveat did not apply.

Steps (after swap + one restart): the open serial_485 becomes the SOLE host owner of `/dev/ttyS5`. Because box/auto_addr are still stock-`.so` and the stock serial_485.so is now `.OFF`, the stock box.so loses its transport, so the CFS will drop offline. This is EXPECTED and fine for bench work; do not chase it.
1. Boot-safe: `grep -iE "Traceback|ReactorError|Config error"` on the last 100 log lines -> expect empty; confirm ready via `fire_gcode.py "M115"`.
2. Transport-reaches-a-device proof: the open serial_485 only proves itself when a consumer sends a frame and gets a CRC-valid reply. A clean auto_addr enroll in the NEXT step IS that proof. In-place, grep the boot log for the open module loading its frame contract with no termios/RS485 error: `grep -iE "serial_485|ttyS5|RS485|rts_on_send"`.

PASS: klippy reaches ready with the open serial_485 loaded, no Traceback/ReactorError, `/dev/ttyS5` opens without a termios/TIOCSRS485 error. Concrete round-trip proof comes from the auto_addr enroll that follows.
FAIL: ttyS5 fails to open, the half-duplex direction is wrong so 0x81/0x82 never answer (documented suspect: try `rts_on_send: -1` in `[serial_485 serial485]`), or any reactor stall on a send. Revert serial_485 to stock and re-confirm.

### 3.3 auto_addr (addressing layer) — PASS 2026-06-20

**RESULT 2026-06-20: PASS.** The open auto_addr enrolled the connected CFS box and sustained the 0xa2 online-check during a completed full-stack G28, with NO key298. **Required fix to PASS: `enable_clm:False`.** With the default `enable_clm:True`, the CLM device pool claims RS485 addrs 0x81-0x84, which collides with the motor_control X servo at 0x81; an earlier 2026-06-20 G28 hit key60 `x_axes is NULL` -> klippy shutdown. After flipping the default to `enable_clm=False` (auto_addr.py:323), X (0x81) resolved cleanly and the enroll + heartbeat were healthy. Keep `enable_clm:False` on any printer where motor_control owns the servos.

Steps (after serial_485 proven + auto_addr swapped + one restart; the one CFS box physically connected/powered):
1. Boot-safe: `grep -iE "Traceback|getsection|ReactorError"` -> expect empty (the getsection flag was a false positive).
2. Single-box discovery: `grep -iE "auto_addr|all online|GET_ADDR_TABLE|0xa[123]|enroll|uniid"`. Expect 0xa1 broadcast -> box answers 0xa3 GET_ADDR_TABLE with its UniID -> mapped to addr 0x01 -> 0xa2 ONLINE_CHECK heartbeat sustains (~1 s cadence).
3. After ~60 s, re-grep the heartbeat and confirm it continues. Note: the box re-enrolls ~35 to 100 s after a restart; allow that settle before declaring fail.

PASS: exactly ONE box enumerates at bus addr 0x01 with a stable UniID, mapped=true, sustained 0xa2 heartbeat over at least 30 s (the same healthy enroll the stock auto_addr_wrapper shows). This also retroactively proves serial_485.
FAIL: box never answers 0xa3 (no enroll), enrolls then de-enrolls when the 0xa2 heartbeat dies (`_process_loop` never starting / 0xa2=0), or more/fewer than one device enumerates. If the heartbeat is dead, revert auto_addr to stock; do not proceed to box.

### 3.4 box (app layer) - ZERO MOTION, read-only

Steps (after serial_485 + auto_addr proven, box enrolled at 0x01, box swapped + one restart):
1. Boot-to-ready with NO ReactorError (the B1 `_deferred_probe` deferral): `grep -iE "Traceback|ReactorError|assert_no_pause"` -> expect empty; confirm ready via the firer.
2. ONE read-only box-op, passing ADDR as an INT: `fire_gcode.py "BOX_GET_BOX_STATE ADDR=1"`, then `"BOX_GET_VERSION_SN ADDR=1"`, then `"BOX_GET_HARDWARE_STATUS ADDR=1 CHANNEL=0"`. These map to wire funcs 0x0a (state word, lo 0x20 loaded / 0x1f feeding), 0x14 (ASCII serial), 0x08 (sensor flag), all reads, all wire-confirmed in `cfs_func_code_map_2026-06-09.md`. Compare against the stock baseline (T1 state=connect, version 1.1.x, slots loaded). Do NOT fire any BOX_CUT / BOX_EXTRUDE / BOX_RETRUDE / tool-change.

PASS: klippy reaches ready with the open box.py and NO ReactorError, and at least one `BOX_GET_*` returns a sane decoded value matching the stock baseline (e.g. state -> LOADED/FEEDING with raw 1a20/1a1f, or version -> an ASCII serial).
FAIL: a ReactorError/assert_no_pause at boot (B1 regression), any `BOX_GET_*` returns NO RESPONSE for an enrolled box, a decoded value contradicts the stock read, or an explicit `BOX_GET_*` drives a key60 box/MCU latch. A clean `/etc/init.d/klipper restart` clears a key60 latch; revert box if it recurs.

### 3.5 motor_control (motion) - LAST, highest risk — PASS (gating rung) 2026-06-20

**RESULT 2026-06-20: PASS on the gating rung (open-driven G28).** With the open motor_control loaded alongside the rest of the open stack, the module found and configured BOTH stock RS485 FOC servos at boot — `x (0x81) re-pushed 0 changed FOC params + applied`, `y (0x82) re-pushed 0 changed FOC params + applied`, then `All motors are normal` — and a supervised `G28` drove X and Y home. No ReactorError, no key798, no homing.py stall-endstop AttributeError. **HARDWARE NOTE: Y is the RMA-replaced STOCK closed-loop FOC servo at addr 0x82, NOT a BTT S42C on STEP/DIR; both X (0x81) and Y (0x82) are RS485 FOC servos.** This satisfies the §3.5 PASS criteria for boot-to-ready FOC handling and the all-axis G28. **NOT separately re-run this session (residual sub-checks to fully close §3.5): step 2 `MOTOR_READ_ADDR` read-only enumerate, and step 4 `ZDOWN_FORCE_STOP` execute post-home.** Run both to close the section, plus a test-print under X/Y load.

Steps (after all of serial_485/auto_addr/box proven, motor_control swapped + one restart; bed CLEAR, operator AT the machine watching, E-stop ready, nozzle NOT hot):
1. Boot-to-ready with NO ReactorError (B2 deferral, read_addr deferred out of klippy:ready): `grep -iE "Traceback|ReactorError|key798|exceeding maximum retry|stall|AttributeError"` -> expect empty. Confirm the ready-time FOC handling: `grep -iE "motor|0x81|0x82|param|All motors"`. With push defaulting OFF the board keeps its flashed tune (correct). BOTH X (0x81) and Y (0x82) are live RS485 FOC servos. [DONE 2026-06-20: both servos found+configured, `All motors are normal`.]
2. Confirm the abort token exists BEFORE homing: `fire_gcode.py "MOTOR_READ_ADDR"` (read-only enumerate) and verify `ZDOWN_FORCE_STOP` is a known command (not `Unknown command`). [RESIDUAL: not separately re-run 2026-06-20.]
3. Supervised single `G28`: `fire_gcode.py "G28"`. Watch the physical home: X on its real !PC7 endstop, Y on its FOC servo (addr 0x82), dual-Z z_align converges. [DONE 2026-06-20: G28 completed, X and Y homed.]
4. Fire `ZDOWN_FORCE_STOP` once to confirm the abort path executes cleanly post-home. [RESIDUAL: not separately re-run 2026-06-20.]

PASS: ready with NO ReactorError; ready-time FOC read/push completes without key798 or a homing.py stall-endstop AttributeError; `MOTOR_READ_ADDR` enumerates the live servo(s); `G28` completes a full all-axis home with z_align converging like stock; `ZDOWN_FORCE_STOP` is registered and executes without error. [Gating rung MET 2026-06-20; the MOTOR_READ_ADDR + ZDOWN_FORCE_STOP sub-checks remain to fully close.]
FAIL: any ReactorError/assert_no_pause at boot, key798 `exceeding maximum retry count`, a homing.py bool/.test AttributeError causing klippy shutdown, `G28` fails or stalls, or `ZDOWN_FORCE_STOP` returns `Unknown command`. Revert motor_control to stock immediately and restart.

### Global safety gates (apply to every cycle)

- This is the owner's daily printer. The STEP 0 backup must exist on `/mnt/UDISK` with a verified MANIFEST.md5 before any swap. Each module's one-line revert is known and readable before its swap. One module per restart cycle; never bulk-swap.
- Confirm SSH reachable and klippy at READY (via the firer, not raw nc) BEFORE and AFTER each swap.
- Restarts are `/etc/init.d/klipper restart`, never a socket FIRMWARE_RESTART. Only prtouch's swap/revert needs the restart run twice.
- serial_485 gate: swapping serial_485 open while box/auto_addr are stock-`.so` WILL drop the CFS offline (two owners of `/dev/ttyS5` cannot coexist). Expected; do not chase it. Run no CFS box-op while the stack is mixed open-transport + stock-app.
- auto_addr / box gate: NO MOTION. Enrollment and status reads only. Box physically connected/powered. No BOX_CUT / BOX_EXTRUDE / BOX_RETRUDE / tool change; box.py choreography is pre-alpha and a wrong slot bitmask or stage byte could feed/cut the wrong slot or ram the toolhead. Read-only `BOX_GET_*` only, ADDR as an INT (a string ADDR previously drove a key60 MCU-shutdown latch).
- motor_control gate: bed CLEAR, operator PHYSICALLY watching (get explicit confirm the bed is clear and they are at the machine before any G28), E-stop in reach, nozzle NOT hot. Confirm `ZDOWN_FORCE_STOP` registered BEFORE the first G28. G28 is supervised single homing only; watch for key798 or a homing.py stall-endstop AttributeError, either means revert. No print or BED_MESH on open motor_control until G28 + ZDOWN_FORCE_STOP are both proven.
- HEAT: nothing in this read-only plan extrudes. If a box load is ever attempted, hotend must be at the 170 C cold-extrude floor. Do not leave the nozzle hot after a shakedown.
- NETWORK: the AIC8800 wifi can drop off the LAN on a too-fast power cycle. If the printer disappears after a restart it is likely the network module, not a port fault; a slow power-down or a second cycle restores it. Always finish a swap in a known-good (reverted-or-validated) state before any power cycle.

## 4. Per-Module Risks and Alpha Criteria

Reviewed the CURRENT on-disk ports, not just the contract-diff `.md` files (which lag the code). Cross-cutting facts (mainline Klipper): klippy:ready and klippy:shutdown run under `reactor.assert_no_pause()`, so a `completion.wait()` / `reactor.pause()` there raises ReactorError. All four swappable ports correctly defer blocking RS485 to reactor callbacks/loops, so NONE has a boot blocker. None hands a non-endstop object to homing/toolhead/endstops, so the bool/.test crash class is structurally absent in all four. The shared half-duplex `/dev/ttyS5` bus with a single `self.pending` slot in serial_485 (bus_lock serializes, purges pending on wait-return) is the dominant runtime-risk family. get_status() dict keys are externally visible (Moonraker/macros), so renames fail silently.

### box.py (klippy-replacements canonical, md5 bb147f0f; MultiColorMeterialBoxWrapper)

Risks: (1) MISSING CHOREOGRAPHY is the headline: 3 classes / 67 methods vs the binary's 10 / 256 (~234 missing). 29 cmd_BOX_* handlers are live (decoded cut/retrude/extrude/extruder-extrude/change-flush/temp/fan/pos + bounded jam-retry) but OFFLINE-UNVERIFIED; a real tool change can mis-feed, fail to advance the state word (0x1a1f feeding -> 0x1a20 loaded), or jam. Never run a CFS print unattended on the first passes. (2) Two token gaps that throw `Unknown command` mid-print: `BOX_MOVE_TO_CUT` is genuinely unregistered, and `SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR` is registered under a near-miss spelling (`BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR`, missing the SET_ prefix). Grep the live box.cfg for both before any test. (3) create_connect uses 0xA3 GET_ADDR_TABLE and returns payload[2:] to match auto_addr's `slot.uniid==ack.uniid`; a wrong offset/func seeds auto_addr with a bad uniid and the 0xa2 heartbeat ticks the slot OFFLINE. Watch that the seed uniid matches the 0xa2 ACK uniid. (4) `_deferred_probe` + `_connect_init` fire create_connect at boot while auto_addr/steer/serial_485 share the bus and a single pending slot; watch for no-response storms. (5) cut is a bounded G0 ram to `[box] cut_pos_y` with a hard abort if switch_pin is absent; verify cut_pos_y stays inside stepper_x/y position_min/max and switch_pin is wired before the first ram. (6) get_status returns `{online, box_count}`-shape keys differing from the binary's; stock Moonraker panels/macros reading specific `box.*` keys get undefined.

Alpha criteria (pre-alpha -> alpha): on the stock Hi with the .py swapped: (a) klippy ready with `[box]` present and box.cfg loaded, zero `Unknown command`/`already registered` at load (full box.cfg macro dry-parse); (b) `BOX_MOVE_TO_CUT` and the SET_-prefixed spelling registered (real or stub), confirmed by issuing every token the live box.cfg calls; (c) a present box probes online at boot, `_connect_init` advances the state word to 0x1a20 in klippy.log, and the seeded uniid is echoed by auto_addr's 0xa2 ACK (slot stays ONLINE, lost_cnt never climbs) across 3 consecutive boots; (d) ONE supervised single-color load via the real choreography (cut -> retrude -> extrude -> extruder-extrude -> change-flush) completes without a jam, without a cold-extrude (170 C floor honored), toolhead never exceeds position_min/max; (e) klippy:shutdown during a box op does not raise. A multi-color/auto-refill print is a separate beta gate.

### motor_control.py (canonical, md5 509e86d8; Motor_Control, scoped to THIS repaired printer)

Confirmed on disk this run: the briefing's B2 boot blocker is already FIXED (`_handle_ready` only does `register_callback(_do_ready_io)`; blocking read_addr runs post-ready), and ZDOWN_FORCE_STOP / TRANSPARENT_SEND / get_status are all present. The shakedown tests the deferred probe + home path, not a boot crash.

Risks: (1) `num_to_addr=0x80+n` is unverified for z/z1/e (only X=0x81, Y=0x82 confirmed). Keep the cfg to X only; if anyone adds a z/z1/e `motor_*_dir` the port may address a colliding device on the shared bus. (2) Fault-decode bit ordering is unverified (`_ERR_NUM_BIT_ORDER` is assumed); `decode_fault()` always logs raw hex too, so trust the raw hex over the decoded ERR_NUM_* name until a faulting capture pins the bit order. (3) Transport divergence: the binary tunnels frames via the MCU transparent_send pair (zero host serial); this port drives `[serial_485 serial485]` directly, making it a SECOND host-side owner of `/dev/ttyS5`. Watch for contention/no-response on X param reads at boot, especially overlapping auto_addr's enroll, which this module kicks off. (4) The `auto_addr:start` emit is load-bearing and one-shot (gated by `_ready_io_started`); if skipped, the entire auto_addr enroll chain dies. (5) `_do_ready_io` is registered by both `_handle_ready` and the patched toolhead's set_motor_pin handler; idempotency depends on `_ready_io_started`. Confirm a single probe burst in klippy.log. (6) push:0 default means FOC params are not re-pushed (board keeps flashed tune), correct and safe, but a freshly-flashed replacement servo would not be provisioned. (7) `ZDOWN_FORCE_STOP` calls `printer.invoke_shutdown`; confirm it halts motion and that no stock macro chains it expecting a soft recover.

Alpha criteria: on the stock Hi (X = RS485 FOC servo 0x81, Y = RMA-replaced STOCK RS485 FOC servo 0x82 — both answer the bus): (a) ready across 3 consecutive boots, NO ReactorError, NO key798/key342, exactly one probe burst [partially met 2026-06-20: one clean ready + G28; the 3-boot repeat not yet logged]; (b) the deferred probe finds BOTH X (0x81 answered) and Y (0x82 answered) and configures each [MET 2026-06-20: `x (0x81) ... applied`, `y (0x82) ... applied`, `All motors are normal`]; (c) `G28` homes X on the physical PC7 endstop and Y via its FOC servo with NO bool/.test homing.py crash [MET 2026-06-20]; (d) `MOTOR_CHECK_PROTECTION_AFTER_HOME` on both present servos returns OK (or logs a fault WITH raw hex) [not separately exercised 2026-06-20]; (e) every `MOTOR_*` token the stock macros/UI call returns without `Unknown command` (no-op acceptable for calibration tokens); (f) `auto_addr:start` observed emitted once and auto_addr enrolls [MET 2026-06-20]; (g) a short print runs X+Y motion without RS485 contention errors [test-print still pending]. push:0 (board keeps flashed tune) is correct for this milestone; z/z1/e addressing and FOC re-push stay out-of-scope.

### steer.py (md5 517a861e; SteerWrapper, peripheral ABSENT on this unit)

Risks: (1) The peripheral is not present, so this is a NEGATIVE/absent-bus test: steer must run idle and NOT wedge the shared bus. The prior failure (GET_STATE timeout=3600 s parking the heartbeat greenlet for an hour) is fixed (GET_STATE now TIMEOUT_SHORT=2 s + back-off after `heartbeat_max_misses=3`, returns reactor.NEVER). Verify on the bench: with no steer at 0x41 the heartbeat fires ~3 times then logs ONE warning and stops; it must NOT keep polling 0x41 forever. (2) Each absent-steer poll holds `serial_485.bus_lock` up to 2 s; 3 misses = up to ~6 s of head-of-line blocking at boot. Watch box.py's 0xa3 / auto_addr enroll timing; if delayed, lower the back-off threshold or gate `_arm_heartbeat` on a config present flag. (3) `_arm_heartbeat` re-arms on any successful STEER_* command; a stray STEER_CREATE_CONNECT macro could re-arm the poll storm. (4) get_status rename risk is MITIGATED: the port restores binary-faithful keys `state`/`enable` plus `connected`/`enabled` aliases; do not drop `state`/`enable`. (5) STATE_POS=3 offsets are into the head-inclusive received frame; the header warns not to "fix" them.

Alpha criteria (absent-peripheral alpha): (a) with `[steer]` present and no hardware, klippy ready and the heartbeat backs off after exactly `heartbeat_max_misses` timeouts, logging ONE warning then reactor.NEVER; (b) the back-off does not measurably delay box.py's enroll or auto_addr's 0xa3 (compare boot timing with `[steer]` removed vs present); (c) STEER_GET_STATE / STEER_CREATE_CONNECT issued manually return TIMEOUT/FAIL gracefully and re-arm only the bounded poll; (d) get_status exposes `state` and `enable`; (e) klippy:shutdown does not raise. Full functional alpha (real connect/get_state against live steer hardware) is deferred until such hardware exists; flag it as absent-verified alpha so REPO_STATUS is honest that the protocol path is untested on metal.

### auto_addr.py (md5 c5fbb233; AutoAddr, RS485 enroll/heartbeat)

Risks: (1) BOOT-BRICK HISTORY (key298): persistence MUST stay JSON-file (write-only-on-change at `<base>/creality/userdata/auto_addr/uniids.json`), NOT SAVE_CONFIG. SAVE_CONFIG forces a klippy restart that config_resets the linux rpi MCU into a shutdown latch every boot. Do not let any fix revert `_save_uniids` to SAVE_CONFIG. Verify an unchanged boot writes ZERO to the JSON. (2) `auto_addr:start` dependency: with `[motor_control] switch=1` the chain waits for motor_control to send `auto_addr:start`; if motor_control is swapped/absent or its emit is removed, auto_addr never enrolls. Confirm the event producer exists on whatever config is tested. (3) Shared-bus contention: the single-owner enroll defers the initial MB 0xa3 to box.py's `box:device_present` seed (initial=True returns early for MB), with a bounded MB-fallback (grace=3 passes, max=8) only if no seed arrives. Watch that the box is enrolled by EITHER the seed OR the fallback exactly once and the 0xa2 heartbeat keeps it ONLINE. (4) Seeded uniid correctness: `_on_box_device_present` trusts box.py's uniid; a bad/empty uniid makes the 0xa2 ACK mismatch and lost_cnt climbs to OFFLINE after MAX_LOST_CNT=3. (5) CLM pool 0x81..0x84 OVERLAPS the motor_control servo addresses (X=0x81, Y=0x82). **REALIZED 2026-06-20:** with the old `enable_clm` default True the CLM stole 0x81, so a G28 hit key60 `x_axes is NULL` -> klippy shutdown -> MAIN-MCU stuck-shutdown latch needing a physical power cycle. **FIX APPLIED:** `enable_clm` default flipped True -> False (auto_addr.py:323 + config-example comment :77), staged not pushed; after the flip the same G28 found X cleanly and the full stack homed. RULE: keep `enable_clm:False` on any printer where motor_control owns the RS485 servos; enable it only with real RS485 CLM steppers and no FOC-servo address collision.

Alpha criteria: on the stock Hi: (a) 3 consecutive boots ready, NO key298 / NO rpi MCU shutdown-latch, uniids.json written only when the uniid genuinely changes (zero writes on an unchanged boot, confirm by timestamp/inode); (b) the present box enrolled exactly once (via `box:device_present` seed in the normal path) and stays ONLINE under the 0xa2 heartbeat for >5 min with lost_cnt never reaching OFFLINE; (c) the bounded MB-fallback 0xa3 enrolls the box within MB_FALLBACK_MAX_PASSES when the seed is suppressed (test by temporarily not loading box) then stops; (d) `PRINT_ADDR_TABLE` shows correct addr/uniid/online for the present box and offline for empty slots; (e) no CLM(0x81)/motor_control(X=0x81) two-owner conflict on the wire (or `enable_clm:False` set and documented); (f) `auto_addr:start` received from motor_control and the initial set completes even if a table is silent; (g) klippy:shutdown stops `_process_loop` without raising. Keep `enable_btm:False` (no BTM hardware) for alpha.

## 5. Code-Completion Roadmap (prioritized; offline vs printer; critical-for-stock-print)

Single-color stock-Hi print critical path = transport (serial_485 OR creality_cfs, single bus owner) + prtouch_v3 (DONE) + motor_control (X/Y home + post-home protection). Multi-color ADDS box.py choreography. steer (AI camera) and filament_rack (RFID) are NOT on the print critical path.

1. box.py - full cut/load/flush/clean tool-change choreography. CRITICAL for a MULTI-COLOR stock print. The flush-MATH layer (material_volume_to_length, cal_flush_list, get_flush_len, convert_scv/tcv, get_flush_temp/get_material_target_temp, quickly_wait_heating) is absent, the BoxState Tn/Tnn per-slot material model (22 of 23 methods) is a 3-attribute shim, and the lifecycle/status-pump/per-failure-class retry machines (box_start_print/box_end_print, heart_process, ~18 *_err_retry_process) are missing. ~234 of 256 methods absent. Now clean-room-implementable because the CFS tool-change is fully wire-decoded + CRC-verified (cfs_func_code_map_2026-06-09.md + cfs_toolchange_reconfirm_2026-06-19.md). OFFLINE to write the choreography + flush-math from the wire map; PRINTER to prove (a tap-free finished multi-color print). THIS IS THE ONE BIG ITEM.

2. box.py - two real token gaps. CRITICAL (a stock box.cfg macro calling either aborts the job): `BOX_MOVE_TO_CUT` genuinely unregistered (port has BOX_MOVE_TO_SAFE_POS + BOX_GO_TO_EXTRUDE_POS but not this); `SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR` is a near-miss spelling. OFFLINE (register the token stub-or-real; confirm spelling against the live box.cfg).

3. motor_control.py - open-port-driven hardware shakedown on the stock Hi. **GATING RUNG DONE 2026-06-20:** the open port drove a full G28, found+configured BOTH X (0x81) and Y (0x82) FOC servos (`re-pushed 0 changed FOC params + applied`, `All motors are normal`), and homed both = working-on-stock. (Supersedes the prior "Y wire-confirmed by passive observation only / open port never drove the bus" status — the open port HAS now driven the bus.) The TEST-PRINT-UNDER-LOAD sub-item is now DONE (2026-06-20: a COMPLETE single-color print sustained X/Y motion under load with post-home protection x/y OK, key798=0). REMAINING to fully close §3.5: the `MOTOR_READ_ADDR` read-only enumerate + the `ZDOWN_FORCE_STOP` post-home execute were NOT separately re-run. push:0 (board keeps flashed tune) was correct for this run; set push:1 only to replay the stock FOC sweep. 0x11 stall is a deliberate no-op. PRINTER (the two sub-checks).

4. serial_485.py - response correlation. NOT critical for the current single-consumer path; goes live the moment box + motor_control + steer share the bus. Correlation is keyed on func-code with first-frame-wins, not on the binary's (notifications_addr, notifications_cmd) 2-tuple; on the shared half-duplex bus a reply from the wrong device can satisfy the wrong waiter once 2+ consumers are live. Also `cmd_send_data_with_response` positional shape diverges, no klippy:shutdown quiesce handler, and the bus_busy guard is a TOCTOU spin not a lock. OFFLINE to fix; PRINTER to prove under multi-consumer contention.

5. prtouch_v3.py - validation breadth, not defects. NOT critical (already verified-on-hardware, committed). Path (a) is now CLOSED: 2026-06-20 the open port drove a full multi-point BED_MESH_CALIBRATE from a print file inside a COMPLETED single-color print (mesh finished + faded at Z 50.4251, key_g28_retry=0 = every point converged). The ONLY remaining un-exercised path is (b) a tap-free FINISHED MULTI-COLOR print (the one prior attempt PAUSED at T1 on a CFS LOAD sensor timeout, not a prtouch fault) — it waits on the open box.py. Helper-class pressure-wave G-codes remain placeholder handlers (owner decides implement-vs-stub). PRINTER (b is a hardware run gated on box).

6. creality_cfs.py - v1.3.0 B1 resolved 2026-06-19 (non-blocking reactor-fd transport; reviewer SAFE_TO_STAGE, mainline-ready for the portable dedicated-port target). NOT on the Hi print path. Remaining gate is empirical hardware validation on a non-Hi host with USB-RS485 + a live CFS (CFS_INIT then CFS_STATUS/CFS_EXTRUDE during a print). Minor non-blocking item: os.write return unchecked (short-write effectively unreachable for 6 to 15 byte frames). On the Hi it must stay a single owner of /dev/ttyS5 (never co-loaded with serial_485). PRINTER/RIG.

7. steer.py - get_status key fix. NOT on the print path. Already restores binary-faithful `state`/`enable` keys per the review; verify they are not dropped. The peripheral is ABSENT, so the rest of the command set (0x0A etc.) is string-derived and unconfirmed by capture. GPL clean-room provenance note: this port is derived-and-cleaned from Creality's shipped steer_wrapper.py source; keep the explicit provenance header and let owner/legal decide publish posture. OFFLINE for the key check; PRINTER-with-peripheral (absent here) to confirm the command set.

8. filament_rack.py / external_material.py - intentional no-op stubs. NOT on the print path. One behavioral consequence to document loudly in printer.cfg: filament_rack no-ops FILAMENT_RACK_PRE_FLUSH / BOX_NOZZLE_CLEAN, so it does NOT purge between colors (box.py now owns the real purge path). Cleanup for publish: delete or wire the 5 dead cmd_* no-op methods that look implemented but are not on the live path, and verify nothing imports FilamentRackWrapper by name (else add an alias). OFFLINE (docs + dead-code cleanup; ship as stubs).

9. motor_control.py - long-tail addressing. NOT on the single-printer stock path. num_to_addr 0x83/0x84/0x85 for z/z1/e coded-but-unverified (no such servo here; confirm the Hi Z topology, expected lead-screw STEP/DIR not RS485 servos), the protection-block bit -> ERR_NUM order unverified (needs a faulting capture), and the motor_extruder_* family + MOTOR_SET_ADDR/MOTOR_FLASH_PARAM provisioning are scoped OUT (the port can never provision/flash a fresh servo). Acceptable for this single-printer patch; a hole only if later promoted to a general replacement. PRINTER (a faulting capture for ERR_NUM; z/z1/e needs hardware that does not exist here).

## 6. Publish Gate Per Module

Per FLEET_POLICY section 4 (promote only when known-good AND hardware-tested), each module must clear this ladder before `creality-klipper-unlocked` / `creality-hi-klipper-unchained` is published:

1. boot-safe: all ports already pass (no klippy crash at boot).
2. scope-complete for its declared role: for box.py the cut/load/flush/clean choreography + flush-math implemented and the 2 token gaps closed; for serial_485 the (addr,cmd) response correlation before any multi-consumer deploy; for motor_control the abort + protection paths present (already on disk).
3. RUN on the stock Hi with logged evidence, via the reversible swap, reaching at least: single-color critical path = serial_485-or-creality_cfs + prtouch_v3 + motor_control X/Y home; multi-color ADDS a clean box.py tool change. **SINGLE-COLOR CRITICAL-PATH RUNG: MET 2026-06-20 — a COMPLETE single-color external-spool print finished cleanly with open serial_485 + auto_addr + motor_control + prtouch_v3 (box was stock).** The multi-color sub-rung (a clean open-box.py tool change) is the only remaining rung-3 item.
4. maturity advanced to at least working-on-stock / beta on the honest ladder (stub -> scaffold -> source-drafted -> working-on-stock -> verified-on-hardware). boots-clean or py_compile/AST is NOT this rung.
5. owner sign-off: repos stay LOCAL-ONLY and are never pushed by an agent; cre-dep-mapper only stages and flags ready-for-owner-review.

Per-module status against the ladder:

- prtouch_v3: clears the FULL gate today (verified-on-hardware, committed 04673b4 / 9ff4674). 2026-06-20 also G28-confirmed AND mesh-from-print-confirmed inside the completed single-color print. Only module at the top rung; the BED_MESH-from-print breadth item is now closed.
- serial_485: rungs 1-3 (single-color critical path) MET 2026-06-20 (carried the whole stack through a COMPLETED single-color print as sole /dev/ttyS5 owner); rung 4 = verified-on-hardware for that path. Rung 2's (addr,cmd) correlation fix (staged #3 build 30f61ec0) is still REQUIRED before any HEAVY multi-consumer deploy — it ran SINGLE-OWNER here, so the heavy-concurrency path is bench-pending, not proven.
- motor_control: rungs 1-2 pass on disk (abort + protection present); rung 3 (single-color critical path) MET 2026-06-20 (drove X/Y home + post-home protection x/y OK + sustained motion through a COMPLETED print under load); rung 4 = verified-on-hardware for that path. The test-print-under-load sub-item is now DONE; to fully close §3.5 on hardware: the MOTOR_READ_ADDR + ZDOWN_FORCE_STOP sub-checks.
- auto_addr: rungs 1-3 (single-color critical path) MET 2026-06-20 (enroll + 0xa2 online-check sustained through the COMPLETED print, no key298) with the REQUIRED enable_clm:False default; rung 4 = verified-on-hardware for that path. key298 persistence must stay JSON-file. Multi-box enrollment still unexercised (one box on the unit).
- box: rung 1 passes; BOX_CHANGE_TOOL choreography implemented + reviewed HARDWARE_READY 2026-06-20 (offline, staged at md5 131328b8 across all 3 copies, NOT deployed — the printer ran STOCK box for the milestone print). Rung 2 partially advanced (the 2 token gaps closed: BOX_MOVE_TO_CUT real + SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR stub alias) but still far off (flush-math + Tn/Tnn + per-failure retry SMs). Rung 3 (a clean tool change on the Hi via the open box.py) is UNRUN and is now the LAST .so-replacement hardware gate — it requires DEPLOYING box.py 131328b8 to the printer. Pre-alpha; the long pole for any multi-color publish.
- steer: may publish as an honest absent-verified alpha (AI camera peripheral absent), OFF the print critical path, with a loud printer.cfg comment; keep the GPL provenance header.
- filament_rack / external_material: may publish as honest stubs (RFID peripheral absent) with a loud printer.cfg comment about no auto-purge between colors.
- creality_cfs: separate target (portable dedicated-port); rig validation on a non-Hi host gates it; not part of the Hi-rootfs publish.

The FFTW publish blocker on `creality-hi-klipper-unchained` is already RESOLVED (zero .a archives remain). The only remaining repo-level gates are this per-module ladder plus owner sign-off. steer and filament_rack/external_material may ship as honest stubs / peripheral-absent rather than block the release.