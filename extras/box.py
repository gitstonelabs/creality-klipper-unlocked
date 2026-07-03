# box.py
# Open reimplementation of Creality's box_wrapper.cpython-39.so (MultiColorMeterialBoxWrapper)
# = the CFS (Creality Filament System) multi-color material-box manager on the Creality Hi.
#
# *** Status: CHOREOGRAPHY IMPLEMENTED -- HARDWARE-PENDING (needs a supervised test print) ***
# 2026-06-08: the tool-change CHOREOGRAPHY + jam/retry was ported from the wire decode of a
# REAL 3-color print (captures/cfs-re/stock_3color_print_REAL_2026-06-08.md +
# cfs_func_code_map_2026-06-08.md). What changed from the prior DEPLOYABLE SCAFFOLD:
#   - Func codes CORRECTED to wire truth. The headline bug: CMD_GET_BOX_STATE was 0x08, which
#     is actually GET_HARDWARE_STATUS -- the scaffold's get_box_state was reading hw-status
#     flags, not the box state word. Fixed to 0x0a (state word hi=0x1a, lo 0x20=loaded /
#     0x1f=feeding). Added CMD_GET_HARDWARE_STATUS=0x08. Filled the previously-None codes
#     (0x0c buffer, 0x0e wheel, 0x0f motor, 0x05 cut-state CANDIDATE, 0x02/0x03 CANDIDATE).
#     Corrected CMD_CREATE_CONNECT 0x01->0xA3 (addressing layer GET_ADDR_TABLE, not app connect).
#   - BoxAction RS485 ops rewritten to the DECODED data formats: channel = slot BITMASK
#     (T0..T3 -> 0x01/0x02/0x04/0x08), extrude [channel][stage], retrude [channel][step], etc.
#   - The BOX_* tool-change handlers (CUT/RETRUDE/EXTRUDE/EXTRUDER_EXTRUDE/FLUSH/temp/fan/pos)
#     drive the decoded sequence via RS485 + self.gcode.run_script_from_command(...) motion.
#   - Jam/retry (BOX_ERROR_CLEAR/RESUME/TNN_RETRY/CHECK_MATERIAL_REFILL) re-run engage+feed+poll.
#
# *** VERIFICATION HONESTY: this is OFFLINE-ONLY. NOTHING here is hardware-validated. ***
# Every motion value comes from the operator's [box] config (box.cfg.from_printer_2026-06-08);
# every func code is wire-decoded but several are CANDIDATE (single-sample): 0x05 cut_state,
# 0x02 filament-sensor string, 0x03 remain-len. A wrong channel bitmask, a wrong stage byte,
# or a missing cutter endstop could feed/cut the WRONG slot or blind-ram the toolhead. The
# cut-ram is GUARDED (aborts if switch_pin is absent). See the per-method SAFETY notes.
#
# Frame contract (serial_485 prepends 0xF7 + appends CRC-8 poly 0x07; returns the WHOLE
# head-inclusive frame [0xF7, addr, len, status, func, *data, crc]): caller passes
# bytes([addr, len, status, func, *data]) where len = len(data)+3. So in a RESPONSE the data
# payload is resp[5:-1] (resp[0]=head, resp[4]=func echo, resp[-1]=crc). CFS uses status 0xFF
# for operational commands, 0x00 for addressing.
#
# *** SINGLE-CONTROLLER ADDRESSING (wire-pinned 2026-06-08). The Creality Hi has ONE 4-slot CFS
# controller at bus addr 0x01. ALL box ops (state/mode/extrude/retrude/...) go to addr=0x01 with
# the SLOT selected by the data-byte bitmask (0x01/0x02/0x04/0x08 = A/B/C/D), NOT by a per-channel
# bus address. The "0x01..0x04 box channel controllers" phrasing in the decode docs is misleading
# for the Hi -- only 0x01 ever appears as a box-op bus addr on the wire (see
# captures/cfs-re/stock_3color_print_REAL_2026-06-08.log lines 1309/2669/2844 extrude A/B/C all
# addr=0x01, 2695/2871 set-mode addr=0x01, 2805 retrude addr=0x01; addr distribution = 0x01/0x41/
# 0x81/0xfe only). cre-klipper-reviewer BLOCKER-1 ("per-channel addr 0x01-0x04") is a CONFIRMED
# FALSE POSITIVE -- do NOT re-introduce per-channel addressing. The SEPARATE per-channel buffer/
# feeder nodes ARE addr 0x81..0x84 (the feed-side 0x11/0x0c) -- that distinction is real, keep it.
#
# *** PRE-TEST CONFIG CHECKS the operator MUST do before the supervised first run ***
#   - CUT-RAM: BOX_CUT_MATERIAL is a G0-to-cut_pos_y ram + post-check via 0x05 cut_state
#     (CANDIDATE) -- it is the stock RAM-AND-VERIFY against the cutter microswitch, NOT an
#     endstop-abort/homing move. It HARD-ABORTS if [box] switch_pin is absent. The operator MUST
#     confirm cut_pos_y on their own printer and WATCH the first cut.
#   - NEGATIVE-X REACH: extrude_pos_x (-18.50 on box.cfg) and clean_right_pos_x (-5) must be
#     reachable vs [stepper_x] position_min, or the G0 will "Move out of range" mid-change. On
#     the captured live printer.cfg [stepper_x] position_min = -19, so extrude_pos_x=-18.50 clears
#     by only 0.5 mm -- verify this margin on YOUR config before the run.
#
# SPDX-License-Identifier: GPL-3.0-or-later ; gitStoneLabs

import logging
import os

STATUS_OPERATIONAL = 0xFF
STATUS_ADDRESSING  = 0x00

# --- safety floors/ceilings for filament motion (hardening pass 2026-06-08) ---
# MIN_EXTRUDE_TEMP: hard cold-extrude floor. ANY G1 E filament move (load feed, flush,
#   change-flush) must verify the EFFECTIVE hotend target >= this before extruding.
#   170 C is below every real filament's melt (PLA ~190, PETG ~230) but above the danger
#   zone where pushing solid filament strips the gears / clogs the path. The config's
#   `above=0.` TEMP check is NOT enough (TEMP=5 would M109 S5 then G1 E -> cold-grind).
#   Klipper's own min_extrude_temp is a backstop; we guard explicitly here so the failure
#   is a clear gcmd.error, not a silent stall at the hotend's min-extrude gate.
MIN_EXTRUDE_TEMP = 170
# MAX_EXTRUDE_FEED: ceiling for a single blind box->nozzle feed (Tn_extrude is 140 mm on
#   the operator's box.cfg). A bad config / param could push a huge length into a possibly
#   empty path; clamp to this. Overridable per-machine via [box] Tn_extrude_max if present.
MAX_EXTRUDE_FEED = 200.0

# FLUSH LOOP constants (2026-06-22, cfs.primitive-audit-and-flush.md FLUSH LOOP SPEC -- supersedes
# the earlier single-purge-floor reading). The change-flush is an N-CYCLE loop of (hotend G1 E purge
# -> POP_FILAMENT_OUT X-endstop wipe). The TOTAL purge length = 76.25 + (5/12)*flush_volume (or the
# macro LEN= override as the TOTAL), verified 3/3 on the wire (vol60->101.25, vol198->158.75,
# vol641->343.33). The total is then SPLIT into per-cycle purges, each capped at the per-cycle cap
# box_need_clean_length_max (= 80 on F018): cycle 1 = cap, the remainder split EQUALLY across
# ceil(remainder/cap) cycles. Verified: 158.75->[80,78.75], 343.33->[80,65.83x4], 101.25->[80,21.25].
#
# *** box_need_clean_length_max is the PER-CYCLE CAP, NOT a ceiling on the total *** (the single most
# load-bearing correction in the audit). The earlier FLUSH_PURGE_LEN_STOCK=158.75 "single-purge floor"
# was the vol=198 case mistaken for a default/floor; it is REVERTED. 158.75 is now just one example
# breakdown, not a constant.
#
# FLUSH_TOTAL_BASE / FLUSH_VOL_COEFF: the total-length formula coefficients (76.25 + (5/12)*vol).
FLUSH_TOTAL_BASE  = 76.25
FLUSH_VOL_COEFF   = 5.0 / 12.0
# FLUSH_CYCLE_CAP_DEFAULT: the per-cycle purge cap when [box] box_need_clean_length_max is absent
# (the Hi box.cfg has no such key). 80 mm = the F018 box_need_clean_length_max the breakdowns verify.
FLUSH_CYCLE_CAP_DEFAULT = 80.0
# FLUSH_TOTAL_DEFAULT: fallback TOTAL when the macro passes no LEN= and [box] exposes no flush_volume.
# A sane configurable total (override per-machine via [box] box_flush_default_len). NOT
# box_need_clean_length(60) and NOT 158.75 -- both were wrong per-audit. ~the vol=198 total as a
# neutral mid default; the slicer normally supplies LEN=/flush_volume so this is rarely hit.
FLUSH_TOTAL_DEFAULT = 158.75
# --- FLUSH SAFETY BOUNDS (2026-06-22, review blocker) ---------------------------------------------
# The flush loop purges filament with the hotend (G1 E). A bad LEN= or a mis-set
# box_need_clean_length_max must NOT be able to run an unbounded purge. These three bounds cap,
# respectively: the TOTAL purge length, the number of purge+wipe cycles, and a single cycle's G1 E.
# Restores the total-purge ceiling HEAD had (which the audit removed) WITHOUT reintroducing it as a
# floor -- it is purely an upper safety clamp. Values chosen well above the verified max real flush
# (vol=641 -> 343.33 total -> 5 cycles -> 80 per cycle), so a legitimate flush is never clamped.
# FLUSH_TOTAL_MAX: hard ceiling on the TOTAL purge length (mm). The largest verified real total is
# 343.33; 600 leaves generous head-room for big flush matrices while still bounding a runaway LEN=.
FLUSH_TOTAL_MAX = 600.0
# FLUSH_CYCLES_MAX: hard ceiling on the number of purge+wipe cycles. The largest verified real run is
# 5 cycles; 10 bounds the loop on a pathological total/cap combination. n > this -> gcmd.error.
FLUSH_CYCLES_MAX = 10
# FLUSH_CAP_MAX: hard ceiling on the per-cycle cap (mm), so box_need_clean_length_max can never make
# one oversized G1 E. The verified per-cycle cap is 80; 160 (2x) bounds a mis-set config key.
FLUSH_CAP_MAX = 160.0
# --- BOX-MOTOR wheel-feed loop (FLUSH REBUILD, 2026-06-25, box_wrapper.flush-feed.decode.md) -------
# THE definitive flush mechanism: the bulk flush feed is the BOX MOTOR over RS-485 reg-0x0e, NOT a
# hotend G1 E purge. The `0x1 0x4 0xff 0xe 0x1` MEASURING_WHEEL GET frame BOTH triggers the box feed
# motor AND reads the wheel float; the stock material_flush @0x13dea8 LOOPS re-polling the wheel and
# comparing the advance (|mm_now - mm_start|) against the computed flush_len until reached. The port
# now drives the box motor with that loop instead of purging the flush length through the hotend.
#   NOZZLE_VOLUME_DEFAULT: the [box] nozzle_volume .so default. The wire pins nozzle_volume/2.4 ==
#   76.25 -> nozzle_volume == 183 on the Hi (box_wrapper.flush-feed.decode.md; NOT the CFS-C 108).
#   flush_len = nozzle_volume/2.4 + (flush_volume/2.4)*flush_multiplier == FLUSH_TOTAL_BASE +
#   FLUSH_VOL_COEFF*flush_volume*flush_multiplier (the port's 76.25 + (5/12)*flush_volume).
NOZZLE_VOLUME_DEFAULT = 183.0
FLUSH_MULTIPLIER_DEFAULT = 1.0
# FLUSH_WHEEL_POLL_DT_S: pacing between successive 0x0e GET polls (each re-triggers the motor + reads
# the wheel). The wire shows ~83 wheel polls across the ~146 mm advance, so a few-Hz cadence.
FLUSH_WHEEL_POLL_DT_S = 0.15
# FLUSH_WHEEL_STALL_S: if |advance| does not grow for this long the box feed has stalled (clog /
# empty path) -> recoverable gcmd.error (mirrors the stock measuring-wheel clog watchdog / key845
# "nozzle is blocked"). The wheel is monotonic during a healthy feed.
FLUSH_WHEEL_STALL_S = 8.0
# FLUSH_WHEEL_STALL_EPS_MM: minimum mm of advance that counts as progress for the stall watchdog.
FLUSH_WHEEL_STALL_EPS_MM = 0.05
# FLUSH_WHEEL_WALL_BUDGET_S: hard wall-clock ceiling on the whole wheel-feed loop. Bounds the
# gcode-mutex hold if the wheel reads keep advancing slowly forever (bad config). The largest verified
# real flush is ~343 mm; at the box feed rate this is well under a minute, so 180 s is generous.
FLUSH_WHEEL_WALL_BUDGET_S = 180.0
# FLUSH_POST_RETRACT_LEN_MM / _VEL: the stock post-flush toolhead retract (G91 / G1 E-1.5 F600 / G90,
# box_wrapper.so last_flush slot 0x141038). KEPT as a toolhead move (decode line 28).
FLUSH_POST_RETRACT_LEN_MM = 1.5
FLUSH_POST_RETRACT_VEL = 600.0
# FLUSH_WHEEL_MIN_FRAC (A1, 2026-06-30 stock-capture decode): per-cycle under-feed/clog watchdog
# threshold. After a HOTEND G1 E purge cycle of `cyc` mm, the measuring wheel should advance ~cyc
# (the hotend pulls filament through it). If it advances < cyc*this fraction, the path is clogging
# -> abort (recoverable, touchscreen RETRY). Conservative (0.30) so normal slip never false-trips;
# the check is also SKIPPED whenever a wheel read returns None (a flaky box-bus read can't false-abort).
FLUSH_WHEEL_MIN_FRAC = 0.30
# BOX_NOZZLE_CLEAN X-endstop wipe (stock box.cfg POP_FILAMENT_OUT): ram the X-min lever (X10) and
# return to extrude_pos_x, repeated 3x, then out to X20. NOZZLE_CLEAN_WIPE_X is the X-min ram target;
# the trailing clear move goes to NOZZLE_CLEAN_WIPE_X + 10. Overridable via [box] nozzle_clean_*.
NOZZLE_CLEAN_WIPE_X = 10.0
NOZZLE_CLEAN_CYCLES = 3


def _printer_base_dir():
    """Replicate extras/base_info.py's base_dir selection self-contained, so this
    module needs no new import (creality-klipper-unlocked has no base_info.py).
    Stock device: /etc/openwrt_release present -> /mnt/UDISK ; else /usr/data.
    Off-device the path simply won't exist, and os.path.exists() returns False
    (no crash) -- which is the only contract the continue-print path needs."""
    try:
        if os.path.exists("/etc/openwrt_release"):
            return "/mnt/UDISK"
    except Exception:
        pass
    return "/usr/data"


class BoxState:
    """Minimal box_state shim (hardware-pending).

    Reproduces ONLY the three attributes Creality's stock core reads off
    box.box_state / box.box_action.box_state during the print / continue-print
    path (firmware-extracted virtual_sdcard.py):
      - tn_save_data_path : str  -- used by check_cfs_enable() as a FILE PATH for
            os.path.exists()/open() (vsd line 311-312). Stock value (box_so.strings:333,
            filament_rack elf-map:168): <base_dir>/creality/userdata/box/tn_data.json.
      - is_continue_print : bool -- SET by cmd_SDCARD_RESUM (vsd line 541). default False.
      - Tn_data : dict          -- READ as Tn_data["enable"] (vsd line 554, 1293).
            Defaults to {"enable": 0} so the subscript can't KeyError; the real CFS
            value comes from tn_data.json once the full port lands.
    The faithful BoxState (box_wrapper.so, 23 methods: modify/get_Tn_data, tn_save_data
    persistence, etc.) is SCOPED FUTURE WORK -- this shim is parity-only so the stock
    continue-print / CFS-metadata path does not AttributeError on the open box port."""

    def __init__(self):
        self.tn_save_data_path = os.path.join(
            _printer_base_dir(), "creality/userdata/box/tn_data.json")
        self.is_continue_print = False
        self.Tn_data = {"enable": 0}


# --- box RS485 application-layer func codes (WIRE TRUTH, decoded 2026-06-08 from the REAL
#     3-color print stock_3color_print_REAL_2026-06-08.log; see cfs_func_code_map_2026-06-08.md).
#     CONFIRMED-PRINT = multi-sample on the wire this print, CRC-verified framing.
#     CANDIDATE = single role / few samples / boot-only -- flagged, not locked. ---
#
# *** TRANSPORT-AGNOSTIC WARNING (deep-dive 2026-06-09, sections 2.1 / items 8-9) ***
# These func codes are NOT shared between the readable CAN-build binary and the Hi RS-485 wire.
# The readable CAN-build module (box_control.pyc, md5 c7a8e0da, from K1_X2000E/K1C/K1MAX OTA)
# uses a DIFFERENT numbering for the data/sensor/RFID/buffer functions. The print-ops CORE
# AGREES between the two and is CRC-verified on real wire (solid).
#
# *** DIVERGENCE RESOLVED EMPIRICALLY on the live Hi RS-485 wire 2026-06-09 (CRC-8 poly 0x07
# verified; see captures/cfs-re/hi_rs485_funccode_capture_2026-06-09.findings.md and
# cfs_func_code_map_2026-06-09.md). The four divergent data/sensor codes are now WIRE-CONFIRMED
# with sample frames: 0x02=slot-material string, 0x05=CUT_STATE, 0x08=GET_HARDWARE_STATUS,
# 0x0c=GET_BUFFER_STATE. The Hi REMAPS these vs the CAN build, so the CAN binary's numbers must
# NOT be used for the Hi wire: CAN 0x02=GET_RFID, CAN 0x05=GET_BUFFER_STATE, CAN 0x08=
# GET_FILAMENT_SENSOR_STATE. The box.py VALUES below already encode the Hi-wire numbers -- correct.
# Still genuinely CANDIDATE (need a tool-change capture): 0x06 param/motor-action, the FULL cut
# sequence (failing-cut case), 0x0e measuring-wheel in isolation, and mid-print GET_RFID/RFID-decode.
# Each constant below is tagged [CORE-AGREE] (Hi wire + CAN binary match, CRC-verified -> solid),
# [WIRE-CONFIRMED] (Hi wire confirmed 2026-06-09, CAN binary uses a different number -> do not cross-use),
# or [WIRE-CANDIDATE] (still not isolated on the Hi wire -> needs a tool-change capture).
CMD_GET_BOX_STATE   = 0x0A   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (get_box_state=0x0a).
                             #   State word hi=0x1a, lo 0x20=loaded/0x1f=feeding. CRC-verified -> solid.
                             #   *** WAS 0x08 in the scaffold (a REAL BUG): 0x08 is GET_HARDWARE_STATUS,
                             #   so the old get_box_state was reading hw-status flags, never the state word.
CMD_GET_HARDWARE_STATUS = 0x08  # [WIRE-CONFIRMED] CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified);
                             #   the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use.
                             #   Hi wire 0x08=GET_HARDWARE_STATUS (TX data=[channel]=0x07; sample
                             #   f70104000807e5 crc=0xe5 OK). *** DIVERGES from CAN binary: there 0x08=
                             #   GET_FILAMENT_SENSOR_STATE. The Hi remaps 0x08. Do NOT lock the role from the CAN
                             #   binary -- the Hi-wire meaning above is the authoritative one for this transport.
CMD_SET_BOX_MODE    = 0x04   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (set_box_mode=0x04).
                             #   data=[mode][channel]. 0001=enter feed; 0100/0200/0400=print mode. Solid.
CMD_GET_BUFFER_STATE = 0x0C  # [WIRE-CONFIRMED] CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified);
                             #   the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use.
                             #   Hi wire 0x0c=GET_BUFFER_STATE (queried on 0x81+ buffer nodes; RX 8-byte block,
                             #   all-zero=empty; sample f7810b000c0000000000000000fb crc=0xfb OK). *** DIVERGES
                             #   from CAN binary: there 0x05=GET_BUFFER_STATE. The Hi remaps buffer-state to 0x0c.
                             #   Do NOT lock the role from the CAN binary -- the Hi-wire meaning above is authoritative.
CMD_SET_PRE_LOADING = 0x0D   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (set_pre_loading=0x0d).
                             #   0f00=arm at start-print, 0f01=disarm at end. CRC-verified -> solid.
CMD_MEASURING_WHEEL = 0x0E   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (clear_measuring_wheel=0x0e).
                             #   data=[0x01]; RX 4-byte monotonic encoder. Solid.
CMD_CTRL_CONNECTION_MOTOR_ACTION = 0x0F  # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary
                             #   (ctrl_connection_motor_action=0x0f). 01=engage feeder motor, 00=release. Solid.
CMD_EXTRUDE_PROCESS = 0x10   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (extrude_process=0x10).
                             #   data=[channel]+stage_bytes; stage ramps 00,04,05,06,0703. CRC-verified -> solid.
CMD_RETRUDE_PROCESS = 0x11   # [CORE-AGREE] CONFIRMED-PRINT 2026-06-08, matches CAN binary (retrude_process=0x11).
                             #   data=[channel][step]; 0100 then 0101. CRC-verified -> solid.
CMD_CUT_STATE       = 0x05   # [WIRE-CONFIRMED] CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified);
                             #   the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use.
                             #   Hi wire 0x05=CUT_STATE (RX data 0x01/0x00; samples f70104000501 1e and
                             #   f70104000500 19, both crc OK, from a real cut at 01:28). *** DIVERGES from CAN
                             #   binary: there 0x05=GET_BUFFER_STATE. The Hi reuses 0x05 for cut-state. Do NOT lock
                             #   the role from the CAN binary -- the Hi-wire meaning above is authoritative.
                             #   NOTE: the FULL cut-state sequence (failing-cut counter-example, all data values)
                             #   still needs a tool-change capture; the role itself is now wire-confirmed.
CMD_GET_FILAMENT_SENSOR_STATE = 0x02  # [WIRE-CONFIRMED] CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified);
                             #   the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use.
                             #   Hi wire 0x02=slot-material string ("A:unknown;B:unknown;C:unknown;D:none;"; TX
                             #   req 0104ff020f, RX f701280002...c4 crc=0xc4 OK). *** DIVERGES from CAN binary:
                             #   there 0x02=GET_RFID. The Hi remaps 0x02 to the slot-material/filament-sensor role.
                             #   Do NOT lock the role from the CAN binary -- the Hi-wire meaning above is authoritative.
CMD_GET_REMAIN_LEN  = 0x03   # [CORE-AGREE] matches CAN binary (update_remain_len=0x03). Per-channel remain value
                             #   (64 64 64 00 = 100/100/100/0). Boot-only sampling on the Hi wire, but the number
                             #   agrees with the binary -> solid number, light sampling.
CMD_GET_VERSION_SN  = 0x14   # [CORE-AGREE] CONFIRMED-BOOT 2026-06-08, matches CAN binary version op=0x14. RX SN string.
# --- addressing layer (NOT app commands; named in plain-text auto_addr_wrapper.py) ---
CMD_CREATE_CONNECT  = 0xA3   # CORRECTED 2026-06-08 (was 0x01 INFERRED/WRONG). This is the ADDRESSING-layer
                             #   GET_ADDR_TABLE: status 0x00, returns the 12-byte UniID -- NOT an app connect.
CMD_VERSION_INFO    = 0xF0   # unchanged (legacy version probe; not seen on this print's wire).
# --- still genuinely unknown -> None so we never send a bogus frame ---
CMD_COMMUNICATION_TEST = None
CMD_GET_RFID           = 0x02   # [WIRE-CONFIRMED func, LABEL-DECODE PENDING] (audit fix #8, 2026-06-22). On the
                                #   Hi RS-485 wire the slot-material/RFID read IS func 0x02 with a slot bitmask
                                #   (== CMD_GET_FILAMENT_SENSOR_STATE; TX 0104ff02[slot], RX the ASCII
                                #   'A:unknown;...' map where 'unknown'=inserted-no-tag, a LABEL=identified). The
                                #   COMMAND is wire-confirmed; the RFID tag-LABEL byte decode out of that response
                                #   still needs a tagged-spool read -> escalated to cre-protocol-decoder. *** Still
                                #   DIVERGES from the CAN binary's get_rfid numbering -- the Hi value above is the one
                                #   for THIS transport; do not cross-use the CAN number.
CMD_EXTRUDE2_PROCESS   = None   # host-side wrapper over 0x10/0x0f; not isolated on this wire.
CMD_TIGHTEN_UP_ENABLE  = None   # not isolated on this wire.

# Box state word (CONFIRMED 2026-06-08). The state word is 2 bytes: hi (0x1a) + lo (toggles).
BOX_STATE_HI       = 0x1A
BOX_STATE_LO_LOADED  = 0x20   # filament loaded / settled
BOX_STATE_LO_FEEDING = 0x1F   # filament feeding (in motion, not yet loaded)

# 0x10 EXTRUDE load ramp stages (CONFIRMED 2026-06-08; init width corrected 2026-06-20): the
# per-load stage bytes that follow the channel byte. Every ramp stage carries TWO stage bytes,
# including the init/first stage. From the wire: [ch]0000 -> [ch]0400 -> [ch]0500 -> [ch]0600
# -> [ch]0703. Each is a list of the data BYTES AFTER the channel byte (so the full data is
# [channel, b0, b1], dlen 3, frame len byte 0x06).
# WIRE-FIDELITY FIX (2026-06-20, confirmed-from-raw): the init entry was [0x00] (single stage
# byte), which would emit data=[channel, 0x00] (dlen 2, len 0x05) -- WRONG. The stock init TX is
# 3 data bytes wide: addr 01 len 06 status ff func 10 data 01 00 00 (ch1) / 02 00 00 (ch2), full
# frame f70106ff10010000c3. Corrected to [0x00, 0x00]. Evidence: hi_rs485_toolchange_capture_
# 2026-06-09.tap.log L722 TX raw=0106ff10010000 dlen=3 (ch1 init), L831 raw=0106ff10020000 (ch2
# init), each paired RX f701040010000f; so_frames.log L281 corroborates the init RX independently.
EXTRUDE_LOAD_RAMP = [[0x00, 0x00], [0x04, 0x00], [0x05, 0x00], [0x05, 0x00], [0x05, 0x00], [0x06, 0x00], [0x07, 0x03]]

# SENSOR-GATED load feed (2026-06-30, feed-to-gears-decode/FEED_TO_GEARS_FIX_DESIGN.md; supersedes
# the 2026-06-23 "bare 0500 top-up" framing). Decoded ground truth: the stock 0x10 ramp is NOT a
# fixed 7-stage list -- it LOOPS the 0500 push and gates the 0600/0703 finalize on the HOST toolhead
# switch [filament_switch_sensor] (nozzle_mcu:PB1, named by [box] filament_sensor:), RE-RUNNING the
# whole cycle until the switch reports filament (box:extrude_process_stage7). extrude_load_ramp_gated
# runs one such cycle; cmd_BOX_EXTRUDE_MATERIAL repeats it. These two bounds cap the loop so a
# missing/false sensor or a jam cannot feed forever; both overridable via [box]
# load_topup_max_bursts / load_topup_wall_budget.
# PER-ARM SELF-LIMIT FIX (2026-06-30, stock-insert-load-decode/FIX_DESIGN.md): the box self-limits
# real feeding to ~3 0x05 pushes per 0x00-init ARM, then fast-acks no-op pushes (wheel advance ~0).
# Stock reaches the gears in ONE arm (3 pushes + the box's continuous feed during the blocking 00/04
# stages). The open must re-arm (re-init 00) the INSTANT the box stops feeding, NOT grind dead pushes
# first: so the per-arm cap is the box's self-limit (~3) + a hair, and a per-push wheel-advance
# watchdog (LOAD_PUSH_*) breaks the inner loop early when 2 consecutive pushes feed nothing. This is
# what turned the 76s/14-cycle creep into stock's smooth ~23s.
LOAD_TOPUP_MAX_BURSTS = 5         # box self-limits to ~3 real 0500 pushes per 00-init arm; cap a hair above
LOAD_TOPUP_WALL_BUDGET_S = 90.0   # wall-clock ceiling for the whole sensor-gated feed (all cycles)
LOAD_PUSH_MIN_ADVANCE = 50.0      # 0x05 wheel-count delta below this = the box fed nothing (~300/real push)
LOAD_PUSH_STALL_LIMIT = 2         # 2 consecutive no-feed pushes => box self-limited this arm -> re-arm now
# Per-0x10-stage blocking-reply timeout (2026-06-22, cfs_stock_load_timing decode). The box HOLDS
# each stage's reply until its mechanical step finishes (init/finalize ~4.5s, 0500 ~2s each); stock
# sends every stage with to=15 and blocks on the reply. This blocking per-stage reply is the REAL
# ready mechanism -- stock uses NO host poll. 15s comfortably covers the ~4.5s init/finalize hold.
EXTRUDE_STAGE_TIMEOUT_S = 15.0
# 0500 in EXTRUDE_LOAD_RAMP is x3 (2026-06-21): the [0x05,0x00] stage is the main slot-feed push
# (slot extruder -> 4-way splitter). The legacy fixed-list path (extrude_load_ramp /
# BOX_EXTRUDE_PROCESS diagnostic) keeps the 3x. The PRIMARY load (BOX_EXTRUDE_MATERIAL) no longer
# uses a fixed count -- it LOOPS the 0500 push until the toolhead switch trips
# (extrude_load_ramp_gated, 2026-06-30); the "3x" was only what the captured slots happened to need.
# 0x11 RETRUDE Tn-retract steps. RETRUDE REBUILD 2026-06-25 (stock-cfs-retract-decode.md C3+C4):
# stock fires the 0x11 RETRUDE as a START/FINISH COMMAND PAIR, BOTH carrying the SLOT BITMASK in
# byte4 -- `0105ff[slot]00` (start) then `0105ff[slot]01` (finish). There is NO `0105ff110000`
# mask-0x00 prime anywhere in any 2026-06-25 decode (the old mask-0x00 prime came from the superseded
# LOAD/print decode and was wrongly carried into the retract path). Both ACK with the IDENTICAL bare
# frame f701030011ca (status 0x00); the finish ACK is SLOW (~9.6s) while the box reels in.
RETRUDE_STEPS = [[0x00], [0x01]]
RETRUDE_START_PHASE  = 0x00   # 0x11 [slot]00 -- START frame (carries the slot bitmask)
RETRUDE_FINISH_PHASE = 0x01   # 0x11 [slot]01 -- FINISH frame (carries the slot bitmask), slow ACK
# Back-compat aliases (the LOAD-side _retry_feed / raw passthrough still reference these names).
RETRUDE_PRIME_PHASE = RETRUDE_START_PHASE
RETRUDE_PULL_PHASE  = RETRUDE_FINISH_PHASE
# RETIRED 2026-06-25 (C3): RETRUDE_PRIME_MASK=0x00 was wire-WRONG -- the START frame carries the slot
# bitmask, not 0x00. Kept defined only so any stale reference does not NameError; the rebuilt loop
# does NOT use it (it passes `channel` to BOTH frames).
RETRUDE_PRIME_MASK  = 0x00

# RETRUDE STATUS bytes -- DEMOTED 2026-06-25 (C4) to OPTIONAL DEFENSIVE LOGGING. Stock does NOT gate
# completion on the 0x11 reply status: the 2026-06-25 capture shows BOTH frames ACK with the identical
# bare frame f701030011ca (status 0x00) and the 0x14/0x16 payloads NEVER appear on the wire. The
# completion gate is the TOOLHEAD filament switch going not-detected (_toolhead_filament_detected()
# == False), corroborated by GET_BOX_STATE 3rd byte 0x00->0x01. These constants remain ONLY so the
# loop can log a 0x14/0x16 reply as a diagnostic note if it ever appears (capture-unconfirmed); they
# no longer DRIVE the loop.
RETRUDE_DONE       = 0x00   # (defensive log only) historically "retract complete"
RETRUDE_INPROGRESS = 0x14   # (defensive log only, capture-unconfirmed) historically "not done"
RETRUDE_EMPTY_NAK  = 0x16   # (defensive log only, capture-unconfirmed) historically "empty-slot NAK"
# func 0x08 hardware-status data byte = filament PRESENT at the grip (so a pull will do work).
HW_STATUS_PRESENT  = (0x02, 0x03)   # DEPRECATED/UNUSED 2026-06-23: WRONG per stock capture. A LOADED
                                    # slot reads 0x08 -> data 0x01 at every unload stage, so 0x08 is NOT
                                    # a present/empty gate. No longer used to skip the retract (UNLOAD U1).
# Stock interleaved toolhead pull (stock-cfs-retract-decode.md:86,111): the .so EMITS a SINGLE
# G1 E-15 F360 between the start and finish frames (box.cfg says -20/600, but the .so derives -15/360
# internally). Literal, NOT buffer_empty_len / Tn_retrude_velocity, NOT per-iteration.
RETRUDE_TOOLHEAD_PULL_MM  = 15.0
RETRUDE_TOOLHEAD_PULL_VEL = 360.0
# FINISH-ACK timeout: the finish (0x11 [slot]01) ACK is held ~9.6s while the box reels the filament
# fully in; ~13s gives headroom over the captured 9.6s without an aggressive timeout.
RETRUDE_FINISH_TIMEOUT_S = 13.0
# COMPLETION wait: after the finish frame, poll the toolhead filament switch for not-detected with a
# generous budget (the switch goes false right at the slow finish ACK ~9.6s in the capture).
RETRUDE_SENSOR_WAIT_S    = 13.0
RETRUDE_SENSOR_POLL_DT_S = 0.25

# UNLOAD/RETRUDE wall-budget policy. RETRUDE REBUILD 2026-06-25 (C4): the completion gate is now the
# TOOLHEAD filament switch, not a 0x11 status loop -- so this is no longer an N-pull auto-retry loop
# but a single stock START/FINISH pair plus a bounded sensor wait. The bounds below still bound the
# worst-case gcode-mutex hold (so the touchscreen RETRY can acquire the mutex) and surface a genuine
# jam as a RECOVERABLE gcmd.error (mirrors stock key849 "failed to exit connections" -> panel RETRY).
#   - RETRUDE_PULL_TIMEOUT_S: per-frame request timeout. MUST EXCEED the ~14s normal reply latency.
#     A healthy pull legitimately takes ~12-14s; 2-3s would time out every healthy pull. 150s would
#     let a silent box hold the gcode mutex for minutes and freeze the touchscreen retry. ~22s is
#     the middle: comfortably past the ~14s normal latency, well short of a multi-minute hold.
#   - RETRUDE_MAX_PULLS: retained only as a defensive bound for the (capture-unconfirmed) 0x14
#     re-pull path; the stock path fires ONE pair and gates on the sensor.
#   - RETRUDE_WALL_BUDGET_S: outer wall-clock budget; the deadline is set BEFORE the start frame and
#     EVERY blocking call is clamped to the remaining budget (timeout=min(PULL_TIMEOUT, remaining)),
#     so the worst-case gcode-mutex hold on a jam is bounded by RETRUDE_WALL_BUDGET_S (~60s) -- not
#     budget + a trailing full 22s pull. This bound is what gates the touchscreen RETRY/CANCEL. On
#     budget exceeded without the sensor clearing we raise a RECOVERABLE gcmd.error
#     so the mutex releases and the panel's retry (re-invoke the unload macro) works.
RETRUDE_PULL_TIMEOUT_S = 22.0
RETRUDE_PREP_TIMEOUT_S = 2.0    # per-frame timeout for the 0x04/0x08 prep block (wire to=2)
RETRUDE_MAX_PULLS      = 4
RETRUDE_WALL_BUDGET_S  = 60.0

ADDR_BOX_MIN, ADDR_BOX_MAX = 0x01, 0x04
# Buffer/feeder nodes live at 0x81 + (channel index). The decode shows GET_BUFFER_STATE and the
# initial feed RETRUDE going to addr 0x81 (channel-A buffer node).
BUFFER_NODE_BASE = 0x80   # buffer node addr = BUFFER_NODE_BASE + channel_index(1..4)

# Slot/tool -> channel BITMASK (CONFIRMED 2026-06-08: the print used 0x01,0x02,0x04 for A,B,C).
# T0/T1/T2/T3 -> 0x01/0x02/0x04/0x08. This is the EXTRUDE/RETRUDE data byte 0, NOT the bus addr.
def tool_to_channel(tool_index):
    """Map a 0-based tool index (T0..T3) to the slot bitmask 0x01/0x02/0x04/0x08.
    SAFETY: a wrong mask feeds the WRONG slot -- bounds-checked, raises ValueError out of range."""
    if tool_index is None or tool_index < 0 or tool_index > 3:
        raise ValueError("tool index %r out of range 0..3" % (tool_index,))
    return 1 << tool_index


def channel_to_tool(channel):
    """Inverse of tool_to_channel: bitmask 0x01/0x02/0x04/0x08 -> tool index 0..3."""
    for i in range(4):
        if channel == (1 << i):
            return i
    raise ValueError("channel mask 0x%02x is not a single slot bit" % (channel,))


class BoxAction:
    """RS485 protocol layer to the CFS boxes via the shared serial_485 transport.

    SINGLE-CONTROLLER ADDRESSING (wire-pinned 2026-06-08): the Hi's one 4-slot CFS controller is
    at bus addr 0x01; ALL box ops go to 0x01 with the slot in the data-byte bitmask. The separate
    per-channel buffer/feeder nodes are addr 0x81-0x84 (feed-side 0x11/0x0c). The EXTRUDE/RETRUDE
    *channel* arg is the slot BITMASK (0x01/0x02/0x04/0x08), a DIFFERENT thing from the bus addr
    -- keep them distinct. Do NOT route per-channel box ops to addr 0x02-0x04 (false positive).

    Missing-CFS tolerance: every op returns None (or a benign default) on no-response and
    never crashes, exactly like the open motor_control, so a bench with no box stays alive."""

    def __init__(self, printer, bus_name="serial485"):
        self.printer = printer
        self.bus_name = bus_name
        self._serial = None

    def _bus(self):
        if self._serial is None:
            self._serial = self.printer.lookup_object("serial_485 " + self.bus_name, None)
        return self._serial

    def _send(self, addr, func, data=(), status=STATUS_OPERATIONAL, timeout=0.1):
        bus = self._bus()
        if bus is None or func is None:
            return None
        payload = bytes([addr, len(data) + 3, status, func]) + bytes(data)
        try:
            return bus.cmd_send_data_with_response(payload, timeout)
        except Exception as e:
            logging.warning("box: RS485 send failed addr=0x%02x func=0x%02x: %s", addr, func, e)
            return None

    @staticmethod
    def _payload(resp):
        """Extract the data payload from a head-inclusive response frame.
        serial_485 returns [0xF7, addr, len, status, func, *data, crc] -> data = resp[5:-1]."""
        if not resp or len(resp) < 6:
            return None
        return bytes(resp[5:-1])

    def buffer_node_addr(self, channel):
        """0x81 + channel_index for the per-channel buffer/feeder node."""
        return BUFFER_NODE_BASE + channel_to_tool(channel) + 1

    # ---- addressing layer ----
    def create_connect(self, addr):
        """0xa3 GET_ADDR_TABLE (addressing layer, status 0x00). Returns the 12-byte UniID
        bytes on success, or None. CORRECTED 2026-06-08: was a 0x01 app connect (wrong).

        SEED-CONTRACT FIX (2026-06-08, single-owner enroll): the 0xa3 ACK data payload is
        [dev_type, mode, *uniid] (auto_addr._handle_response parses uniid = data[2:]). The raw
        _payload(resp) here is resp[5:-1] = the WHOLE [dev_type, mode, *uniid] block, NOT the
        uniid alone. This uniid is handed to auto_addr via box:device_present and auto_addr stores
        it as slot.uniid; the box's 0xa2 ONLINE_CHECK ACK is then matched with
        slot.uniid == ack.uniid where ack.uniid is ALSO data[2:]. If create_connect returned the
        dev_type/mode-prefixed block, the seed's slot.uniid would carry the extra two leading
        bytes, the 0xa2 ACK would NEVER match, lost_cnt would climb, and the slot would go OFFLINE
        again -- a silent de-enroll. So strip the leading [dev_type, mode] to return the true
        12-byte uniid, matching auto_addr's own representation exactly."""
        resp = self._send(addr, CMD_CREATE_CONNECT, status=STATUS_ADDRESSING, timeout=2.0)
        payload = self._payload(resp)
        if payload is None or len(payload) < 2:
            return None
        return payload[2:]   # drop [dev_type, mode]; return the uniid bytes only

    # ---- state / status reads ----
    def get_box_state(self, addr, timeout=0.1):
        """0x0a GET_BOX_STATE. RX is a 4-byte word [b0,b1,b2,b3].
        BOX-CONNECT F1 (2026-06-29): `timeout` passthrough. The cold-boot connect probe passes
        timeout=12.0 because the box slave-MCU's turnaround after its ~9.5s wake needs more than the
        0.1s idle default (a 0.1s single shot returned None -> the box-never-online bug). retry is NOT
        used here (retry=True x 12s would block the bus_lock ~60s/attempt); the _deferred_probe re-arm
        absorbs the documented "first 0x0a after a quiet period is None". The idle _poll_box_state keeps
        the 0.1s default.
        CORRECTED 2026-06-20 (cre-protocol-decoder, cfs.load-feed-choreography.protocol-decode.md,
        CRC-verified on both boxes): the real load/print-ready flag is data[3]==0x02 (1:1 with the
        SET_MODE 0x04 [slot]00 print-mode command). b0/b1 are an OPAQUE firmware base that drifts
        per box/firmware (0x1a20 pre-RMA -> 0x1b26/0x1c24 post-RMA -> 0x1d21 live) and carry NO
        load info. The old 2-byte hi==0x1a/lo==0x20 gate was the DRY-PURGE cause: live state
        1d21_0002 had data[3]=0x02 (loaded) but failed b0==0x1a -> false 'not loaded' -> 20mm probe.
        Returns {fw_base,substatus,print_mode,loaded,feeding,hi,lo,raw} or None on no-response.
        Caveat: data[3]==0x02 = the box accepted print mode (box-side loaded/locked); it is NOT a
        hotend-reached confirmation -- the toolhead filament_switch_sensor is that backstop."""
        resp = self._send(addr, CMD_GET_BOX_STATE, timeout=timeout)
        d = self._payload(resp)
        if d is None or len(d) < 4:
            return None
        # INSERT-EVENT (2026-06-21, cfs.insert-event-slot-state.protocol-decode.md): the frame
        # STATUS byte (resp[3]) is the box's async-event channel. 0x00 = idle/steady; 0x30 =
        # UPDATE_STATE async push (a slot changed -- re-read material/remain). 0x16 = transient
        # cal noise (ignore). During an insert the box fires 0x30 repeatedly with data[0] stepping
        # a PHASE counter (0x02 detected -> 0x01 seating -> 0x03 ready / completion).
        # PHASE GATING (2026-06-21, blocking review [2]): stock re-reads ONLY on the completion
        # edge event_phase(data[0])==0x03 -- it ignores phases 0x02 (detected) and 0x01 (seating),
        # so the slot re-read fires ONCE per insert, not three times across the cal phases. This
        # also matches the open-box root cause: a box that stalls at phase 0x02 and never reaches
        # 0x03 has NOT completed the insert, so re-reading then would cache a half-seated slot.
        # We gate on status==0x30 AND data[0]==0x03. The event carries NO slot id (the host
        # re-reads 0x02/0x03 to learn which slot changed -- see _on_insert_event). 'event'/
        # 'insert_event'/'event_phase' are ADDITIVE keys -- no existing key changes, so load/
        # unload/refill gating is untouched.
        status = self._reply_status(resp)         # resp[3] (None if frame short)
        ev_phase = d[0] if status == 0x30 else None  # data[0] = insert PHASE counter on a 0x30 event
        # INSERT-CAL STALL DETECTION (2026-06-21, cfs.insert-cal-choreography decode, ADDITIVE).
        # The open box wedges DURING the autonomous insert-cal in STATUS 0x16 with data[3]==0x04
        # ("waiting / cannot-proceed") and never reaches the phase-03 completion edge -- so the
        # slot never registers and the panel stays empty. STOCK NEVER emits STATUS 0x16 nor any
        # data[3]==0x04 anywhere in the capture; the cal feed is CONTROLLER-INTERNAL (zero host
        # feed frames on the wire during cal -- wire-verified: the first box 0x10 feed frame is the
        # SEPARATE LOAD ramp, 74 s AFTER phase-03). So this is a BOX-INTERNAL stall, NOT a missing
        # host drive: there is no host frame the open port can send during cal to un-stick it (see
        # the decode + the SAFETY note in _on_insert_event). We DETECT and SURFACE it (additive
        # 'cal_stalled' key + a logged diagnostic) rather than blind-driving a motor.
        cal_stalled = (status == 0x16 and d[3] == 0x04)
        return {"fw_base": (d[0] << 8) | d[1],   # opaque firmware base (0x1a20..0x1d26); NOT a flag
                "substatus": d[2],                # 0x00 = OK
                "print_mode": (d[3] == 0x02),     # box accepted print mode for the slot
                "loaded":  (d[3] == 0x02),        # the real load gate (box-side loaded/locked)
                "feeding": (d[3] == 0x00),        # feed/change mode (not yet print-locked)
                "hi": d[0], "lo": d[1],           # back-compat fw-base bytes; do NOT gate on these
                "event": status,                  # frame STATUS byte (async-event channel)
                # insert_event = the COMPLETION edge stock acts on (phase 0x03 in ANY slot's byte).
                # FIX 2026-06-21 (hw-confirmed): the 0x30 data is a 4-byte PER-SLOT phase array
                # [slot1,slot2,slot3,slot4]; the old gate checked only d[0] (slot 1), so a slot 2/3/4
                # insert (phase in d[1]/d[2]/d[3]) never fired -> the slot never registered. Fire on
                # phase 0x03 in any slot byte; _on_insert_event then re-reads all 4 and registers it.
                "insert_event": (status == 0x30 and 0x03 in (d[0], d[1], d[2], d[3])),
                "event_phase": ev_phase,          # data[0] phase on a 0x30 event (None otherwise)
                # cal_stalled = the open-box-only wedge (STATUS 0x16 + data[3]==0x04). Additive
                # diagnostic; no existing key/gate changes. Surfaced to the panel + logged once/edge.
                "cal_stalled": cal_stalled,
                "raw": d.hex()}

    def get_hardware_status(self, addr, channel=0x00):
        """0x08 GET_HARDWARE_STATUS. data=[channel]; RX ready/busy flags. Returns the first
        flag byte (e.g. 0x07 ready) or None. WIRE-CONFIRMED on the Hi RS-485 wire 2026-06-09
        (CRC-verified); the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use."""
        resp = self._send(addr, CMD_GET_HARDWARE_STATUS, [channel])
        d = self._payload(resp)
        if d is None or len(d) < 1:
            return None
        return d[0]

    def get_buffer_state(self, buf_addr):
        """0x0c GET_BUFFER_STATE on a buffer node (0x81+). RX 8-byte block; all-zero=empty.
        Returns {"bytes","empty"} or None. WIRE-CONFIRMED on the Hi RS-485 wire 2026-06-09
        (CRC-verified); the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use."""
        resp = self._send(buf_addr, CMD_GET_BUFFER_STATE, [0x0B])
        d = self._payload(resp)
        if d is None:
            return None
        return {"bytes": d.hex(), "empty": all(b == 0 for b in d)}

    def measuring_wheel(self, addr):
        """0x0e MEASURING_WHEEL. data=[0x01]; RX 4-byte big-endian word. Returns the value as a
        big-endian UINT32 or None. CONFIRMED 2026-06-08.

        DECODE NOTE (2026-06-20, cfs.load-feed-choreography.protocol-decode.md Addendum 2,
        correction 3): the 4-byte word is actually a big-endian IEEE-754 FLOAT (klippy decodes
        0xc499c5bf -> -1230.18 mm). The wheel float is NEGATIVE and climbs in MAGNITUDE as filament
        feeds (-462 -> -761 -> -1077). This method still returns the BE uint32: the only consumer is
        the MONOTONIC-ADVANCE check in _verify_feed_wheel / cmd_BOX_MATERIAL_CHANGE_FLUSH, and
        because the negative floats keep the sign bit set, their uint32 representation ALSO increases
        monotonically (0xc3e73523 < 0xc43e3d57 < 0xc486b514), so advance detection is correct as-is.
        It is the WRONG UNITS if ever compared to stock length math -- for a real fed-mm value decode
        as struct.unpack('>f', d[0:4])[0]. Left as uint32 since no behavior is gated on the magnitude."""
        resp = self._send(addr, CMD_MEASURING_WHEEL, [0x01])
        d = self._payload(resp)
        if d is None or len(d) < 4:
            return None
        return (d[0] << 24) | (d[1] << 16) | (d[2] << 8) | d[3]

    def measuring_wheel_mm(self, addr):
        """0x0e MEASURING_WHEEL decoded as a SIGNED mm value (big-endian IEEE-754 float).
        This is the same `0x1 0x4 0xff 0xe 0x1` GET frame as measuring_wheel(): on the stock
        firmware that frame BOTH triggers the box feed motor to advance AND reads back the wheel
        position (box_wrapper.so material_flush @0x13dea8 -- box_wrapper.flush-feed.decode.md,
        2026-06-25). klippy decodes the word as a float, e.g. 0xc499c5bf -> -1230.18 mm; the wheel
        is NEGATIVE and climbs in magnitude as filament feeds. The flush wheel-target loop in
        cmd_BOX_MATERIAL_CHANGE_FLUSH uses the ABS magnitude advance (|mm_now - mm_start|) against the
        computed flush_len, exactly the stock convergent loop (diff vs target). Returns the float mm,
        or None on no-response/short frame. measuring_wheel() (uint32) is kept for the monotonic
        advance checks that do not need true units."""
        import struct
        resp = self._send(addr, CMD_MEASURING_WHEEL, [0x01])
        d = self._payload(resp)
        if d is None or len(d) < 4:
            return None
        try:
            return struct.unpack(">f", bytes(d[0:4]))[0]
        except Exception:
            return None

    def get_filament_sensor_state(self, addr):
        """0x02 slot-material string. WIRE-CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified);
        the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use. RX is the
        ASCII "A:..;B:..;C:..;D:..;" material map (e.g. "A:unknown;B:unknown;C:unknown;D:none;").
        Returns the decoded ASCII or None."""
        resp = self._send(addr, CMD_GET_FILAMENT_SENSOR_STATE)
        d = self._payload(resp)
        if d is None:
            return None
        return d.rstrip(b"\x00").decode("ascii", "replace")

    def get_remain_len(self, addr):
        """0x03 (CANDIDATE 2026-06-08, boot-only): per-channel remain value bytes. Returns the
        raw byte list or None. Not re-confirmed mid-print."""
        resp = self._send(addr, CMD_GET_REMAIN_LEN)
        d = self._payload(resp)
        if d is None:
            return None
        return list(d)

    # ---- insert / presence reads (slot-mask aware, 2026-06-20 decode) ----
    # cfs.load-feed-choreography.protocol-decode.md Addendum 2, change (D): on a physical filament
    # INSERT the controller (addr 0x01) auto-feeds the new slot to its park on its OWN MCU and
    # emits ZERO host-driven 0x10/0x11 feed frames; the host learns of the insert via async 0x0a
    # state-event pushes (status 0x30) then PRESENCE-READS the slot via 0x02 READ_MATERIAL and 0x03
    # READ_REMAIN with a slot bitmask. These are the slot-mask-aware variants of
    # get_filament_sensor_state / get_remain_len (which send the bare func with no mask). The open
    # box must NOT host-drive a feed-to-buffer on insert -- it presence-detects with these.
    def read_material(self, addr, slot_mask=0x0F, timeout=0.1):
        """0x02 READ_MATERIAL with a slot bitmask (0x0f = all A-D, 0x01 = A...). RX is the ASCII
        per-slot material map 'A:unknown;B:none;C:none;D:none;' -- 'none' = empty slot, 'unknown' =
        inserted but no RFID match, a label = identified. Wire (CRC-clean): TX 0104ff020f RX
        f701220002 413a756e6b6e6f776e3b... a2. Returns the decoded ASCII or None on no-response."""
        resp = self._send(addr, CMD_GET_FILAMENT_SENSOR_STATE, [slot_mask], timeout=timeout)
        d = self._payload(resp)
        if d is None:
            return None
        return d.rstrip(b"\x00").decode("ascii", "replace")

    def read_remain(self, addr, slot_mask=0x0F, timeout=0.1):
        """0x03 READ_REMAIN with a slot bitmask. RX is one byte per slot (e.g. 0x64=100 for an
        occupied slot, 0x00 empty). Wire (CRC-clean): TX 0103..03 01 RX f70107000363 64ffffff b7
        (slot A=0x64), TX 0f RX ...0003 64000000. Returns the raw byte list or None. byte!=0 on a
        slot => filament present in that slot (use with get_buffer_state all-zero = parked short)."""
        resp = self._send(addr, CMD_GET_REMAIN_LEN, [slot_mask], timeout=timeout)
        d = self._payload(resp)
        if d is None:
            return None
        return list(d)

    def get_version_sn(self, addr):
        resp = self._send(addr, CMD_GET_VERSION_SN)
        d = self._payload(resp)
        if d is None:
            return None
        return d.rstrip(b"\x00").decode("ascii", "replace")

    def version_info(self, addr):
        resp = self._send(addr, CMD_VERSION_INFO, [0x00])
        d = self._payload(resp)
        if d is None:
            return None
        return d.rstrip(b"\x00").decode("ascii", "replace")

    def cut_state_code(self, addr):
        """0x05 CUT_STATE raw reply byte (or None). WIRE-CONFIRMED on the Hi RS-485 wire (CRC-verified);
        the CAN-build binary uses a DIFFERENT number for this function -- do not cross-use. Decoded
        values (2026-06-22, stock-vs-empty capture comparison):
          0x00 = cut OK -- EVERY real stock cut returns this (cfs_stock_toolchange, the real 3-color
                 print, and insert-load all reply f7010400050019 = data 0x00).
          0x02 = NOTHING CUT -- slot empty / no filament at the blade. The ONLY value seen when the
                 panel rams a cut on an already-empty slot (cfs_slot2_retract: f7010400050217). NOT a
                 failure; it just means there was nothing there to cut.
          0x01 = cut-state-set, seen transiently on a real cut.
        A failing-cut counter-example (filament present but blade jammed) is still uncaptured, so an
        unexpected non-0x00/non-0x02 byte stays 'cut not confirmed'."""
        resp = self._send(addr, CMD_CUT_STATE)
        d = self._payload(resp)
        if d is None or len(d) < 1:
            return None
        return d[0]

    def cut_state(self, addr):
        """0x05 CUT_STATE as a bool: True if the reply byte is 0x00 (cut OK), False if non-zero,
        None on no-response. See cut_state_code for the raw byte + the 0x00/0x01/0x02 semantics. A
        non-0x00 is treated as 'cut not confirmed' by the choreography (it logs and lets the operator
        decide; it does NOT proceed silently as if the cut succeeded)."""
        code = self.cut_state_code(addr)
        return None if code is None else (code == 0x00)

    # ---- mode / motor / pre-load ----
    def set_box_mode(self, addr, mode, channel=0x00):
        """0x04 SET_BOX_MODE. data=[mode][channel]. mode 0x00 enter-feed (channel 0x00) or
        per-channel print mode (mode=channel bitmask, second byte 0x00 -- see the wire:
        0100/0200/0400). CONFIRMED 2026-06-08."""
        resp = self._send(addr, CMD_SET_BOX_MODE, [mode, channel])
        return resp is not None

    def set_print_mode(self, addr, channel):
        """Enter per-channel PRINT mode: wire shows `04 0100`/`0200`/`0400` = [channel][0x00]."""
        return self.set_box_mode(addr, channel, 0x00)

    def enter_feed_mode(self, addr, channel=0x01):
        """Enter feed mode for the SELECTED slot: wire `04 [0x00][channel]` (slot A = 0001). This is
        the stock load's op-start frame (LOAD BLOCKER L1). channel is the slot byte; default 0x01=A
        is the boot connect-init value, the load handler passes the resolved slot channel."""
        resp = self._send(addr, CMD_SET_BOX_MODE, [0x00, channel])
        return resp is not None

    def ctrl_motor(self, addr, engage):
        """0x0f CTRL_CONNECTION_MOTOR_ACTION. 0x01 engage feeder, 0x00 release. CONFIRMED 2026-06-08."""
        resp = self._send(addr, CMD_CTRL_CONNECTION_MOTOR_ACTION, [0x01 if engage else 0x00])
        return resp is not None

    def set_pre_loading(self, addr, mask, phase=None, timeout=0.1):
        """0x0d SET_PRE_LOADING. data = [mask][phase].

        GENERALIZED 2026-06-20 (cfs.load-feed-choreography.protocol-decode.md Addendum 2, change
        (E)): the data byte pair is [mask][phase], NOT a fixed 0x0f-prefixed arm/disarm. The wire
        uses several pairs:
          - start-print arm / end-print disarm:  0f00 (arm) / 0f01 (disarm)   [from the 3-color print]
          - connect-time pre-load self-check:    0001 (init) -> 0f01 -> 0f02  [4-slot mask 0x0f, phase 1 then 2]
          - a single-slot would use a 1-hot mask (01/02/04/08).
        Phase 2 (0f02) BLOCKS ~38 s on the wire while the controller does its per-slot servo settle.

        BACK-COMPAT: callers that still pass a bool `arm` get the legacy behaviour
        (set_pre_loading(addr, True) -> [0x0f,0x00] arm; False -> [0x0f,0x01] disarm). New callers
        pass explicit (mask, phase) bytes, e.g. set_pre_loading(addr, 0x00, 0x01) for the connect
        init pair, set_pre_loading(addr, 0x0f, 0x01) / (addr, 0x0f, 0x02) for the 4-slot phases."""
        if phase is None:
            # Legacy 2-arg form: `mask` is the arm bool. arm True -> 0f00, False -> 0f01.
            mask, phase = 0x0F, (0x00 if mask else 0x01)
        resp = self._send(addr, CMD_SET_PRE_LOADING, [mask & 0xFF, phase & 0xFF], timeout=timeout)
        if resp is None:
            return False
        # The reply STATUS byte (frame[3]) must be 0x00 (ACK). A 0x16 NAK means the controller did
        # NOT finish -- e.g. the host hung up before the ~38 s phase-2 (0f02) servo settle, which
        # latches the box into the 0x0a status-0x16 / d3=04 insert-cal WEDGE (root cause 2026-06-21,
        # cfs.insert-wedge-rootcause.md). Treat any non-ACK as failure so the caller knows the
        # pre-load did not complete. (Wire: ACK f70103000d9e, NAK f70103160db7.)
        st = self._reply_status(resp)
        if st != 0x00:
            logging.warning("box: set_pre_loading addr=0x%02x [%02x %02x] NOT ACKed (status=%s); "
                            "pre-load incomplete", addr, mask & 0xFF, phase & 0xFF,
                            ("0x%02x" % st) if st is not None else "None")
            return False
        return True

    # ---- extrude / retrude (channel = slot bitmask) ----
    def extrude(self, addr, channel, stage_bytes, timeout=EXTRUDE_STAGE_TIMEOUT_S):
        """0x10 EXTRUDE. data=[channel]+stage_bytes. stage_bytes is one entry of EXTRUDE_LOAD_RAMP
        (e.g. [0x00], [0x04,0x00], [0x07,0x03]). CONFIRMED 2026-06-08. Returns the resp or None.

        STOCK-FIDELITY TIMING (2026-06-22, cfs_stock_load_timing decode): the box HOLDS each 0x10
        stage's reply until that stage's mechanical step completes (init/finalize ~4.5s, 0500 ~2s
        each). Stock sends each stage with to=15 and BLOCKS on the reply -- this per-stage blocking
        reply IS the real, correct ready mechanism (there is NO host poll). The old timeout=0.5 was
        far too short: the init/finalize stages take ~4.5s, so the open port returned early and
        raced the next stage. Use EXTRUDE_STAGE_TIMEOUT_S (~15s) to match the stock per-stage hold."""
        return self._send(addr, CMD_EXTRUDE_PROCESS, [channel] + list(stage_bytes),
                          timeout=timeout)

    def extrude_load_ramp(self, addr, channel):
        """Run the full decoded load ramp 00,0400,0500,0600,0703 for one channel to COMPLETION.

        BUG-2 FIX (2026-06-20): return the number of stages SENT (always the full ramp), NOT the
        number that ACKed. The stock wire fires the ramp back-to-back; every stage is issued
        regardless of whether a busy box ACKs each one in time. The old version returned the ACK
        count, so a box that was busy feeding (and so did not reply within the per-stage timeout)
        reported "1/5 ramp" even though all 5 stage frames were sent -- it looked like an
        abandoned ramp when the ramp had actually run. We still SEND all stages here (the loop
        always iterates the whole ramp); the ACK count is available via extrude_load_ramp_detail
        for diagnostics. Tolerant of silence (a busy/feeding box is normal during the load)."""
        sent, _acked = self.extrude_load_ramp_detail(addr, channel)
        return sent

    def extrude_load_ramp_detail(self, addr, channel):
        """As extrude_load_ramp but returns (stages_sent, stages_acked). stages_sent is always
        len(EXTRUDE_LOAD_RAMP) -- every stage frame is issued. stages_acked is best-effort (a box
        busy executing the feed legitimately drops some ACKs)."""
        sent = 0
        acked = 0
        for stage in EXTRUDE_LOAD_RAMP:
            resp = self.extrude(addr, channel, stage)
            sent += 1
            if resp is not None:
                acked += 1
        return sent, acked

    def extrude_load_ramp_gated(self, addr, channel, sensor_fn, deadline_fn,
                                max_pushes=LOAD_TOPUP_MAX_BURSTS):
        """ONE stock-faithful 0x10 ramp CYCLE with the 0x05 push LOOPED and the 0x06/0x07 finalize
        GATED on the toolhead filament switch -- the real stock behavior decoded 2026-06-30
        (feed-to-gears-decode/STOCK_feed_to_gears.md Q1/Q2/Q4). The wire is NOT the fixed list
        [0,4,5,5,5,6,7]: stock REPEATS the 0500 push (the feed+measure stage) and issues 0600
        within 2-5 ms of the toolhead switch event (box:extrude_process_stage7), in EVERY captured
        run. Three pushes only LOOKED fixed because that is what those slots happened to need.

        Cycle: 0000 (init) -> 0400 (engage) -> (0500 push)* -> [switch] -> 0600 (settle) -> 0703
        (finalize). The 0500 push repeats until sensor_fn() latches True (filament reached the
        toolhead, i.e. past the gears) or the bound trips. The loop EXIT is the SWITCH, never a fixed
        push count. The box can also demand an extra push by replying status 0x0c (stock T1A2); since
        the exit is the switch, the loop re-checking sensor_fn() at the top already absorbs that -- a
        0x0c just costs one more push. Every blocking extrude() is clamped to the remaining wall
        budget via deadline_fn().

        Returns True if the switch latched in this cycle (0600/0703 were issued), else False (the
        caller re-runs the cycle or bounds out). NOTE: serial_485.send_with_response parks the
        greenlet on reactor.completion().wait, so the toolhead-switch button event is serviced by the
        reactor DURING each ~2 s 0500 block -- sensor_fn() sees the trip without an explicit dwell."""
        # init + engage (EXTRUDE_LOAD_RAMP entries 0 and 1; 3 data bytes each).
        self.extrude(addr, channel, [0x00, 0x00],
                     timeout=min(EXTRUDE_STAGE_TIMEOUT_S, max(0.0, deadline_fn())))
        self.extrude(addr, channel, [0x04, 0x00],
                     timeout=min(EXTRUDE_STAGE_TIMEOUT_S, max(0.0, deadline_fn())))
        # 0500 push LOOP. EXIT (primary) = the toolhead switch. EXIT (secondary, 2026-06-30
        # stock-insert-load-decode): the box SELF-LIMITS this arm -- it feeds ~3 real 0x05 pushes
        # (wheel ~+300 each) then fast-acks no-op pushes (wheel ~0), and only a fresh 00 re-arm makes
        # it feed again. So when 2 consecutive pushes advance the wheel < LOAD_PUSH_MIN_ADVANCE, break
        # and let the caller re-arm, instead of grinding the full max_pushes of dead no-ops (the creep).
        pushes = 0
        last_wheel = None
        stalled = 0
        while pushes < max_pushes and deadline_fn() > 0:
            if sensor_fn() is True:
                break
            resp = self.extrude(addr, channel, [0x05, 0x00],
                                timeout=min(EXTRUDE_STAGE_TIMEOUT_S, max(0.0, deadline_fn())))
            pushes += 1
            w = self._extrude_wheel(resp)          # cumulative wheel float, or None (non-wheel ack)
            if w is not None and last_wheel is not None:
                if abs(w - last_wheel) < LOAD_PUSH_MIN_ADVANCE:
                    stalled += 1
                    if stalled >= LOAD_PUSH_STALL_LIMIT:   # box self-limited -> re-arm with a fresh 00
                        break
                else:
                    stalled = 0
            if w is not None:
                last_wheel = w
        switched = (sensor_fn() is True)
        # 0600 settle + 0703 finalize -- only AFTER the switch tripped, exactly like stock (0600 was
        # issued 2-5 ms after the stage7 event in T1A1/T1B/T1C; never before it). Finalize reply
        # status 0x0e (T1A/T1B) OR 0x00 (T1C) both mean done; extrude() does not gate on the status.
        if switched and deadline_fn() > 0:
            self.extrude(addr, channel, [0x06, 0x00],
                         timeout=min(EXTRUDE_STAGE_TIMEOUT_S, max(0.0, deadline_fn())))
            self.extrude(addr, channel, [0x07, 0x03],
                         timeout=min(EXTRUDE_STAGE_TIMEOUT_S, max(0.0, deadline_fn())))
        return switched

    @staticmethod
    def _extrude_wheel(resp):
        """Cumulative measuring-wheel float carried in a 0x05 EXTRUDE reply
        [f7,addr,07,status,10, b0,b1,b2,b3, crc] -- the SAME BE IEEE-754 word as the 0x0e wheel read
        (negative; magnitude grows ~300 counts per REAL push, ~0 when the box fast-acks a self-limited
        no-op). Returns the float, or None for a non-wheel ack (the 03-len 00/04/06/07 replies carry no
        wheel). Lets extrude_load_ramp_gated detect the per-arm self-limit without a separate 0x0e read."""
        if not resp or len(resp) < 6:
            return None
        d = bytes(resp[5:-1])
        if len(d) < 4:
            return None
        import struct
        try:
            return struct.unpack(">f", d[0:4])[0]
        except Exception:
            return None

    def retrude(self, addr, channel, step_bytes):
        """0x11 RETRUDE. data=[channel]+step_bytes ([0x00] then [0x01]). CONFIRMED 2026-06-08.

        NOTE: timeout=0.5 here is the LEGACY fire-and-forget form (used by BOX_RETRUDE_PROCESS and
        the LOAD-side _retry_feed, which only count ACKs). The UNLOAD/retract path must instead use
        retrude_status() below, which raises the timeout to cover the ~12-14s the box HOLDS a pull
        reply and DECODES the completion status. Do not use this 0.5s form to gate a real retract --
        it cannot see the completion reply."""
        return self._send(addr, CMD_RETRUDE_PROCESS, [channel] + list(step_bytes), timeout=0.5)

    @staticmethod
    def _reply_status(resp):
        """Return the box reply STATUS byte (frame[3]) from a head-inclusive response frame
        [0xF7, addr, len, status, func, *data, crc], or None if the frame is missing/short.
        For RETRUDE the meaning lives entirely in this byte (reply carries no data):
        0x00=RETRUDE_DONE, 0x14=RETRUDE_INPROGRESS."""
        if not resp or len(resp) < 5:
            return None
        return resp[3]

    def retrude_status(self, addr, channel, phase, timeout=RETRUDE_PULL_TIMEOUT_S):
        """0x11 RETRUDE with the reply STATUS decoded (the UNLOAD/retract gate).
        phase 0x00 = prime (fast ~0.25s reply), 0x01 = pull (box holds the reply ~12-14s until the
        stroke completes). Returns the status byte: 0x00 done, 0x14 in-progress, None on no-reply
        within `timeout`. The caller (the bounded pull loop) decides retry/escalation policy."""
        resp = self._send(addr, CMD_RETRUDE_PROCESS, [channel, phase & 0xFF], timeout=timeout)
        return self._reply_status(resp)

    def retrude_steps(self, addr, channel):
        """Run the 2-step Tn retract (0100 then 0101) for one channel. Returns stages that responded.
        LEGACY ACK-COUNT form (BOX_RETRUDE_PROCESS); does NOT decode completion status or loop --
        the real unload uses the wrapper's bounded pull loop. Kept for the raw passthrough command.
        LATENT (non-blocking): step [0x00] here is a PRIME and emits [channel,0x00], i.e. the slot in
        the mask byte (frame 0105ff<ch>1100), whereas the stock prime uses mask 0x00 (0105ff110000 --
        see RETRUDE_PRIME_MASK / _retrude_pull_loop). This is harmless for the raw passthrough but
        would be wrong if BOX_RETRUDE_PROCESS were ever used to drive a real prime; use the bounded
        pull loop for real unloads."""
        ok = 0
        for step in RETRUDE_STEPS:
            if self.retrude(addr, channel, step) is not None:
                ok += 1
        return ok


# Every BOX_* gcode the stock .so registers / box.cfg macros call. Real handlers are attached for
# the decoded choreography + RS485 ops; the rest get a logged no-op so box.cfg never hits
# "unknown command". Genuinely-unknown tokens stay stubs (see CMD_*=None above).
BOX_GCODES = [
    "BOX_CREATE_CONNECT", "BOX_UPDATE_CONNECT", "BOX_COMMUNICATION_TEST", "BOX_GET_BOX_STATE",
    "BOX_GET_VERSION_SN", "BOX_SET_BOX_MODE", "BOX_SET_PRE_LOADING", "BOX_GET_BUFFER_STATE",
    # BOX_GET_RFID stays in the registration list but now has a real explicit handler
    # (cmd_BOX_GET_RFID, 0x02 slot-material read) -- it is NO LONGER a _make_stub no-op (audit fix #8).
    "BOX_GET_FILAMENT_SENSOR_STATE", "BOX_GET_HARDWARE_STATUS", "BOX_GET_RFID", "BOX_GET_REMAIN_LEN",
    "BOX_GET_FLUSH_LEN", "BOX_GET_FLUSH_VELOCITY_TEST", "BOX_GET_GCODE_USED_TNN",
    "BOX_MEASURING_WHEEL", "BOX_CTRL_CONNECTION_MOTOR_ACTION", "BOX_TIGHTEN_UP_ENABLE",
    "BOX_EXTRUDE_PROCESS", "BOX_EXTRUDE_2_PROCESS", "BOX_RETRUDE_PROCESS", "BOX_EXTRUDE_MATERIAL",
    "BOX_RETRUDE_MATERIAL", "BOX_RETRUDE_MATERIAL_WITH_TNN",  # _WITH_TNN1 is CREATED by box.cfg's rename_existing macro -- never register it here
    "BOX_EXTRUDER_EXTRUDE", "BOX_EXTRUSION_ALL_MATERIALS", "BOX_EXTRUDE_ZLIFT",
    "BOX_CUT_MATERIAL", "BOX_CUT_POS_DETECT", "BOX_CUT_HALL_ZERO", "BOX_CUT_HALL_TEST",
    "BOX_CHECK_MATERIAL_REFILL", "BOX_MATERIAL_FLUSH",  # BOX_CHECK_MATERIAL is a box.cfg [gcode_macro] -- never register it here
    "BOX_MATERIAL_CHANGE_FLUSH", "BOX_GENERATE_FLUSH_ARRAY", "BOX_SHOW_FLUSH_LIST",
    "BOX_SET_TEMP", "BOX_SAVE_FAN", "BOX_RESTORE_FAN", "BOX_GO_TO_EXTRUDE_POS", "BOX_MOVE_TO_SAFE_POS",
    # token gap #1 (2026-06-20): BOX_MOVE_TO_CUT was genuinely UNREGISTERED. Stock
    # gcode_macro.cfg (QUIT_MATERIAL, DO_CUT, CANCEL_PRINT) calls it with NO params; absent here
    # it raised "Unknown command" and ABORTED the job. Real handler = position the toolhead at the
    # cut pre-position (pre_cut_pos_x/y), matching the binary's host-orchestrated move_to_cut.
    "BOX_MOVE_TO_CUT",
    "BOX_SET_CURRENT_BOX_IDLE_MODE", "BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR", "BOX_ENABLE_CFS_PRINT",
    "BOX_ENABLE_HEART_PROCESS", "BOX_DISABLE_HEART_PROCESS", "BOX_ENABLE_AUTO_REFILL",
    "BOX_ERROR_CLEAR", "BOX_ERROR_RESUME_PROCESS", "BOX_POWER_LOSS_RESTORE",
    "BOX_UPDATE_SAME_MATERIAL_LIST", "BOX_MODIFY_TN", "BOX_MODIFY_TN_DATA", "BOX_MODIFY_TN_INNER_DATA",
    "BOX_SHOW_TNN_INNER_DATA", "BOX_TNN_RETRY_PROCESS", "BOX_TEST_MAKE_ERROR",
    # contract-diff #2 fix (2026-06-06): lifecycle / choreography tokens the stock CFS macros
    # call MID-JOB. These were absent from the list, so a print-time `BOX_START_PRINT` etc.
    # raised "Unknown command" and ABORTED the print. Registered here (real handler if decoded,
    # else logged no-op stub). BOX_SET_TEMP is intentionally NOT re-listed: already present above.
    "BOX_START_PRINT", "BOX_END_PRINT", "BOX_END", "BOX_SEND_DATA", "BOX_CUT_STATE",
    # BOX_NOZZLE_CLEAN stays registered here but has a real explicit handler (cmd_BOX_NOZZLE_CLEAN,
    # the POP_FILAMENT_OUT X-endstop wipe the flush loop calls once per cycle) -- NOT a stub.
    "BOX_TN_EXTRUDE", "BOX_NOZZLE_CLEAN", "BOX_BLOW",
    # tool-change orchestration entry point (2026-06-20): the single end-to-end change command
    # that sequences the wire-locked choreography. Not a stock .so token -- a clean-room
    # orchestrator over the decoded primitives. Wired to the slicer change in box.cfg (see
    # MultiColorMeterialBoxWrapper._change_tool / the box.cfg integration note).
    "BOX_CHANGE_TOOL",
]


class MultiColorMeterialBoxWrapper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        # Cutter-cal polarity session gate (armed by CUTTER_POLARITY_CHECK). CUT_POS_DETECT refuses
        # to run until armed -- the fork's native key6 'already-triggered' raise is dead code, so
        # this operator-acknowledged gate is the mandatory front-stop before any blade-ward creep.
        self._cutter_polarity_ok = False

        # Clean-room note (2026-06-06): this stores the OPERATOR'S OWN values from
        # their printer.cfg [box] section (config.get returns the user's config
        # strings), captured so Klipper's strict config-option check passes and so
        # the values are available for the cut->retract->extrude->flush choreography.
        # These are user-supplied config strings, NOT protocol bytes and NOT any
        # fragment copied from Creality's box_wrapper.so -- the [box] option NAMES come
        # from the stock box.cfg config surface, the VALUES are whatever the user set.
        # CASE-FOLD FIX (2026-06-20, BUG 1): Python's configparser lowercases ALL option
        # names (default optionxform), so config.get_prefix_options("") returns
        # 'tn_retrude'/'tn_extrude_temp'/... -- never the mixed-case 'Tn_retrude' spelling
        # used in box.cfg. The per-op handlers looked these up by their MIXED-CASE name via
        # _pf("Tn_retrude") -> self.params.get("Tn_retrude") -> MISS -> None, which is why
        # BOX_RETRUDE_MATERIAL logged "Tn_retrude=None" and BOX_EXTRUDER_EXTRUDE logged
        # "no Tn_extrude_temp", while BOX_MATERIAL_CHANGE_FLUSH "worked" only because its
        # _pf("Tn_extrude_temp", 220.0) default coincidentally equals the config value (220),
        # masking the same miss. All-lowercase keys (box_need_clean_length, switch_pin,
        # detour_y) matched and worked. Store params under lowercased keys and look them up
        # case-insensitively in _pf so every handler reads [box] the SAME working way.
        self.params = {}
        for opt in config.get_prefix_options(""):
            try:
                self.params[opt.lower()] = config.get(opt)
            except Exception:
                pass
        bus_name = config.get("bus", "serial485")
        self.box_count = config.getint("box_count", 4, minval=1, maxval=4)
        # box-controller bus address. *** SINGLE-CONTROLLER ADDRESSING (wire-pinned 2026-06-08).
        # The Creality Hi has ONE 4-slot CFS controller at bus addr 0x01; the SLOT is selected
        # by the data-byte bitmask (0x01/0x02/0x04/0x08), NOT by a per-channel bus address. The
        # raw 3-color print (captures/cfs-re/stock_3color_print_REAL_2026-06-08.log) proves it:
        #   line 1309 addr=0x01 func=0x10 data=010000  (extrude ch A)
        #   line 2669 addr=0x01 func=0x10 data=020000  (extrude ch B)
        #   line 2844 addr=0x01 func=0x10 data=040000  (extrude ch C)
        #   line 2695 addr=0x01 func=0x04 data=0200    (set-mode ch B)
        #   line 2871 addr=0x01 func=0x04 data=0400    (set-mode ch C)
        #   line 2805 addr=0x01 func=0x11 data=0200    (retrude ch B)
        # The only bus addresses that appear are 0x01 (box ops), 0x81 (buffer/feeder node),
        # 0x41/0xfe (addressing/broadcast) -- 0x02/0x03/0x04 NEVER appear as a bus addr.
        # *** DO NOT "fix" this to per-channel addr 0x01-0x04: that is a CONFIRMED FALSE POSITIVE
        # (cre-klipper-reviewer BLOCKER-1, disproven by the wire above). The per-channel slot
        # lives in the DATA byte; the controller addr stays 0x01. The separate buffer/feeder
        # node addr (0x81 + channel) for the feed-side 0x11/0x0c is a DIFFERENT thing -- keep it.
        self.box_addr = config.getint("box_addr", 1, minval=ADDR_BOX_MIN, maxval=ADDR_BOX_MAX)
        self.action = BoxAction(self.printer, bus_name)
        self.online = {}           # addr -> last get_box_state result
        # Per-SLOT presence/material cache (2026-06-21, insert-event + connect slot-read).
        # Keyed by 0-based tool index 0..3 (= slot bitmask 0x01/0x02/0x04/0x08 on the SINGLE
        # controller -- NOT a per-channel bus addr; see the addr-vs-slot note above). Each value:
        #   {"present": bool, "material": str|"-1", "remain": int|-1}
        # Populated at connect (0x02[0x0f]+0x03[0x0f]) and on each 0x0a status-0x30 insert event.
        # get_status._tn(idx) reads this so an inserted slot surfaces on the touchscreen. Tolerant
        # of a silent CFS: an absent key reads as the disconnect-default in _tn.
        self.slots = {}
        # Per-addr insert-cal stall flag (2026-06-21, cfs.insert-cal-choreography decode). Set when
        # a box wedges mid-cal (STATUS 0x16/d3=0x04) and cleared on recovery; edge-logged by
        # _note_cal_stall and surfaced by get_status so the empty-panel symptom is explained, not
        # silent. Pure diagnostic -- no host frame is driven on a stall (the wedge is box-internal).
        self._cal_stalled = {}         # addr -> True once a PERSISTENT non-settle has been warned
        self._cal_stall_since = {}     # addr -> monotonic time the box entered the active/cal state
        # RETRACT-CONTEXT guard (2026-06-22, cfs_retract_0x16_empty_slot_not_wedge decode). Set
        # while an UNLOAD/retract pull loop is running. During a retract the 0x0a state word LATCHES
        # to status 0x16 / d3=0x04 (the SAME signature as the insert-cal wedge) -- but here it is the
        # transient retract-in-progress / empty-slot NAK, NOT an insert-cal stall. _note_cal_stall
        # must NOT mis-attribute it to "filament insert-cal" while this is set (the reported wrong
        # message). Cleared in a finally so an aborted retract does not leave it stuck.
        self._in_retract = False
        # PRE-LOAD SINGLE-OWNER GUARD (2026-06-21, cfs.preload-ownership-fix.md). Init in __init__
        # (NOT _handle_ready) because cmd_BOX_SET_PRE_LOADING is registered here and is callable the
        # instant gcode dispatch begins; if these were only set at klippy:ready, a BOX_SET_PRE_LOADING
        # arriving first would AttributeError out of the handler and invoke_shutdown the printer.
        # _preload_done[addr]=True once the full connect pre-load (0x0d 0001/0f01/0f02) completes;
        # _preload_inflight[addr]=True while the ~39 s phase-2 settle runs, so the touchscreen's 4x
        # boot BOX_SET_PRE_LOADING calls and _connect_init collapse to ONE clean, un-interleaved run.
        self._preload_done = {}        # addr -> True once the full connect pre-load completed
        self._preload_inflight = {}    # addr -> True while the full pre-load sequence is running
        # Same pre-ready-callable rationale (M2, 2026-07-03 review): cmd_BOX_SET_PRE_LOADING now
        # also touches the probe-chain state, so default-init ALL of it here too; _handle_ready
        # re-initializes the same fields (idempotent) when the probe chain actually arms.
        self._probe_attempts = 0
        self._connected = set()
        self._polling_started = False
        self._probe_gated = False
        self._ui_probe_rearm_pending = False
        self._motor_gate_deadline = None

        # Snapshot store for fan save/restore (BOX_SAVE_FAN/BOX_RESTORE_FAN).
        self._fan_snapshot = None
        # The channel (slot bitmask) the choreography is currently operating on. Set by
        # BOX_* handlers via the TNN/CHANNEL param; defaults to channel A (0x01) so a bare
        # call is at least addressable. SAFETY: a wrong channel feeds the wrong slot.
        self._cur_channel = 0x01

        # box_state shim (hardware-pending). Stock Creality core reaches box_state via TWO
        # paths and BOTH must resolve to the SAME object:
        #   - box.box_state.tn_save_data_path / .is_continue_print  (vsd 311,541)
        #   - box.box_action.box_state.Tn_data["enable"]            (vsd 554,1293)
        self.box_state = BoxState()
        self.box_action = self.action
        self.box_action.box_state = self.box_state

        explicit = {
            "BOX_CREATE_CONNECT": self.cmd_BOX_CREATE_CONNECT,
            "BOX_GET_BOX_STATE": self.cmd_BOX_GET_BOX_STATE,
            "BOX_GET_HARDWARE_STATUS": self.cmd_BOX_GET_HARDWARE_STATUS,
            "BOX_GET_BUFFER_STATE": self.cmd_BOX_GET_BUFFER_STATE,
            "BOX_GET_FILAMENT_SENSOR_STATE": self.cmd_BOX_GET_FILAMENT_SENSOR_STATE,
            "BOX_GET_RFID": self.cmd_BOX_GET_RFID,   # 0x02 slot-material/RFID read (audit fix #8)
            "BOX_GET_REMAIN_LEN": self.cmd_BOX_GET_REMAIN_LEN,
            "BOX_GET_VERSION_SN": self.cmd_BOX_GET_VERSION_SN,
            "BOX_SET_BOX_MODE": self.cmd_BOX_SET_BOX_MODE,
            "BOX_SET_PRE_LOADING": self.cmd_BOX_SET_PRE_LOADING,
            "BOX_MEASURING_WHEEL": self.cmd_BOX_MEASURING_WHEEL,
            "BOX_CTRL_CONNECTION_MOTOR_ACTION": self.cmd_BOX_CTRL_CONNECTION_MOTOR_ACTION,
            "BOX_CUT_STATE": self.cmd_BOX_CUT_STATE,
            "BOX_EXTRUDE_PROCESS": self.cmd_BOX_EXTRUDE_PROCESS,
            "BOX_RETRUDE_PROCESS": self.cmd_BOX_RETRUDE_PROCESS,
            # --- tool-change choreography primitives (decoded 2026-06-08) ---
            "BOX_CUT_MATERIAL": self.cmd_BOX_CUT_MATERIAL,
            "BOX_RETRUDE_MATERIAL": self.cmd_BOX_RETRUDE_MATERIAL,
            "BOX_EXTRUDE_MATERIAL": self.cmd_BOX_EXTRUDE_MATERIAL,
            "BOX_EXTRUDER_EXTRUDE": self.cmd_BOX_EXTRUDER_EXTRUDE,
            "BOX_MATERIAL_CHANGE_FLUSH": self.cmd_BOX_MATERIAL_CHANGE_FLUSH,
            "BOX_MATERIAL_FLUSH": self.cmd_BOX_MATERIAL_FLUSH,
            "BOX_NOZZLE_CLEAN": self.cmd_BOX_NOZZLE_CLEAN,  # X-endstop wipe (stock M1501, 2026-06-22)
            "BOX_SET_TEMP": self.cmd_BOX_SET_TEMP,
            "BOX_SAVE_FAN": self.cmd_BOX_SAVE_FAN,
            "BOX_RESTORE_FAN": self.cmd_BOX_RESTORE_FAN,
            "BOX_GO_TO_EXTRUDE_POS": self.cmd_BOX_GO_TO_EXTRUDE_POS,
            "BOX_MOVE_TO_SAFE_POS": self.cmd_BOX_MOVE_TO_SAFE_POS,
            "BOX_MOVE_TO_CUT": self.cmd_BOX_MOVE_TO_CUT,  # token gap #1 (2026-06-20)
            # --- error / jam / retry (decoded 2026-06-08) ---
            "BOX_ERROR_CLEAR": self.cmd_BOX_ERROR_CLEAR,
            "BOX_ERROR_RESUME_PROCESS": self.cmd_BOX_ERROR_RESUME_PROCESS,
            "BOX_TNN_RETRY_PROCESS": self.cmd_BOX_TNN_RETRY_PROCESS,
            "BOX_CHECK_MATERIAL_REFILL": self.cmd_BOX_CHECK_MATERIAL_REFILL,
            # --- single end-to-end tool-change orchestration (2026-06-20) ---
            "BOX_CHANGE_TOOL": self.cmd_BOX_CHANGE_TOOL,
        }
        self._skipped = []
        for name in BOX_GCODES:
            handler = explicit.get(name, self._make_stub(name))
            self._register(name, handler)

        # Bare aliases the stock .so registers ALONGSIDE the BOX_-prefixed tokens (contract-diff
        # #2, 2026-06-06). Each bare alias points at the SAME handler as its prefixed form.
        bare_aliases = {
            "SET_BOX_MODE": self.cmd_BOX_SET_BOX_MODE,
            "GET_VERSION_SN": self.cmd_BOX_GET_VERSION_SN,
            "CUT_POS_DETECT": self.cmd_CUT_POS_DETECT,
            "CUTTER_POLARITY_CHECK": self.cmd_CUTTER_POLARITY_CHECK,
            # token gap #2 (2026-06-20): the stock .so registers SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR
            # (SET_ prefix; confirmed in box_so.strings:363 + cython-api offset 0x1bff00). The port
            # only registered the near-miss BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR (no SET_), so a macro
            # calling the real spelling hit "Unknown command". Alias the SET_-prefixed name to the
            # SAME handler (currently the logged no-op stub; promote to a real handler when the
            # nozzle-clear-print mode func code is decoded). Old spelling kept (still in BOX_GCODES).
            "SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR": self._make_stub("SET_BOX_MODE_PRINT_WHEN_NOZZLE_CLEAR"),
        }
        for name, handler in bare_aliases.items():
            self._register(name, handler)

        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        logging.info("box(open): loaded, bus=%s, %d BOX_* + %d bare aliases requested, "
                     "%d skipped (already owned by a macro/module)%s",
                     bus_name, len(BOX_GCODES), len(bare_aliases), len(self._skipped),
                     (": " + ", ".join(self._skipped)) if self._skipped else "")

    # ---- lifecycle ----
    def _handle_ready(self):
        # B1 fix (2026-06-06): the klippy:ready handler runs under
        # reactor.assert_no_pause(); doing blocking RS485 I/O here raises
        # ReactorError at every boot. Defer the probe into a reactor callback
        # that dispatches AFTER ready, outside assert_no_pause. Register only here;
        # no bus I/O. *** DO NOT move any blocking I/O into this method. ***
        # BOOT-RACE RETRY STATE (2026-06-08, single-owner enroll fix): the boot-time
        # get_box_state probe can transiently return None while the bus is busy / the box
        # is mid-boot (wire-pinned: cfs_tap_a3fix RX t=9.954 0x01 frame=None even though the
        # SAME box answers 0x0a 4/4 on demand seconds later). The old probe ran ONCE and, on
        # that single None, skipped _connect_init entirely -> no uniid read -> no
        # box:device_present -> auto_addr never seeded -> 0xa2 heartbeat dead. We now re-arm
        # the probe a BOUNDED number of times (PROBE_RETRY_MAX over PROBE_RETRY_DELAY s) for
        # any box that has not yet connected, until it answers, then give up gracefully.
        self._probe_attempts = 0
        self._connected = set()        # addrs whose _connect_init completed (box:device_present sent)
        self._polling_started = False  # idle 0x0a poll chain armed once the first box connects
        self._probe_gated = False      # one-shot guard so the auto_addr:start path + the fallback
        #                                timer cannot both launch a probe chain.
        self._ui_probe_rearm_pending = False  # H4 (2026-07-03): at most ONE probe re-arm may be
        #                                pending from BOX_SET_PRE_LOADING; the touchscreen fires it
        #                                4x at boot and each re-arm would otherwise register its own
        #                                concurrent _deferred_probe timer (4 overlapping 12s probes).
        # BUS-OWNERSHIP GATE (B1, 2026-06-30): the motor probe (motor_control._do_ready_io) must own
        # the 0xF7 bus ALONE while it enumerates + configures the X/Y FOC servos -- our 0x01-0x04 0x0a
        # scan interleaving with the directed servo reads is what starved Y ("silent -> skipping").
        # _deferred_probe waits while motor_control.bus_owned is True. _motor_gate_deadline BOUNDS that
        # wait: if the motor probe is still flagged busy past the deadline (a wedged probe), the box
        # proceeds anyway so a stuck motor can NEVER wedge the box connect forever. Set at first probe.
        self._motor_gate_deadline = None
        # (the pre-load single-owner guards _preload_done/_preload_inflight are init in __init__, not
        # here, so cmd_BOX_SET_PRE_LOADING cannot hit an AttributeError if it arrives before ready.)
        # F4b (2026-06-29 box-connect): GATE the connect probe on auto_addr:start, not klippy:ready.
        # auto_addr only ASSIGNS the box to 0x01 (0xa0 SET_SLAVE_ADDR) AFTER the servo enumerate ends
        # and it emits auto_addr:start; the box then needs a ~9.5s slave-MCU wake. Probing at ready
        # (the old behavior) ran ~50s too early -- it missed the not-yet-assigned box AND its 12s shots
        # would starve the assign. We now start the probe BOX_CONNECT_GATE_DELAY after auto_addr:start.
        # A fallback timer probes anyway if auto_addr:start never fires (e.g. a config with no
        # motor_control to emit it), so a non-Hi setup still connects.
        self.printer.register_event_handler("auto_addr:start", self._on_auto_addr_start_probe)
        self.reactor.register_callback(self._probe_fallback,
                                       self.reactor.monotonic() + self.PROBE_FALLBACK_DELAY)

    # Bounded boot-probe retry (never busy-waits, never blocks klippy:ready -- each attempt is a
    # separate reactor callback PROBE_RETRY_DELAY apart).
    PROBE_RETRY_MAX = 8         # ~ up to 8 attempts
    PROBE_RETRY_DELAY = 1.0     # seconds between attempts (re-armed via reactor timer)
    # F4b box-connect gating (2026-06-29): the connect probe runs after auto_addr has assigned the box.
    BOX_CONNECT_GATE_DELAY = 12.0  # after auto_addr:start: covers the 0xa0 assign + the ~9.5s box wake
    # MUST exceed the time-to-auto_addr:start (the 22s silent-Y enumerate + configure pushes it to
    # ~71s on this Hi). Too short and the fallback probes BEFORE the assign -- its 12s shots then both
    # miss the unassigned box AND hog the bus_lock so auto_addr can't send the 0xa0 assign (observed:
    # a 45s fallback fired at boot+45s, ~26s before auto_addr:start, and starved the assign). 120s lets
    # the gated path win normally; the fallback only matters on a config with no motor_control at all.
    PROBE_FALLBACK_DELAY = 120.0
    # IDLE STATE POLL (2026-06-21, insert-event-delivery fix): the 0xF7 bus is host-initiated, so
    # the box can only deliver its async insert event (0x0a status 0x30) as the status byte of a
    # reply to a host 0x0a poll. Without a continuous idle poll the event never reaches the host
    # (box stalls with lights cycling, panel empty -- wire-confirmed cfs_open_insert_attempt). Stock
    # polls 0x0a continuously; we mirror that with a self-re-arming register_callback chain (the same
    # proven idiom as the probe retry -- post-ready, blocking RS485 reads are legal in a callback).
    POLL_INTERVAL = 1.0         # seconds between idle box-state polls
    # Connect-init SET_PRE_LOADING phase timeout: the 4-slot pre-load phases (0x0d 0f01/0f02) block
    # on the wire while the controller does its per-slot servo settle (phase 2 ~38-39 s). Stock waits
    # with a 1200 s ceiling; the open port had left these at the 0.1 s default, so the host hung up
    # after 100 ms and the box NAKed (status 0x16) -> the 0x0a 0x16/d3=04 insert-cal WEDGE (root
    # cause 2026-06-21 cfs.insert-wedge-rootcause.md). Give them a real, generous timeout. Boot-safe:
    # _connect_init runs in the deferred (pause-legal) probe callback, so the long wait never blocks
    # the reactor (the bus send yields via comp.wait).
    CONNECT_PRELOAD_TIMEOUT = 90.0
    # How long the box may sit in the active/cal state (0x0a status 0x16 / d[3]=0x04) before
    # _note_cal_stall calls it a real non-settle. That state is STOCK'S NORMAL boot/active state
    # (cfs_stockboot shows it 548x) and a normal insert-cal passes through it for tens of seconds,
    # so only a box that NEVER relaxes to settled idle (status 0x00) past this budget is genuinely
    # stuck. Generous so a normal cal never trips it.
    CAL_STALL_WARN_S = 60.0

    def _on_auto_addr_start_probe(self):
        # F4b (2026-06-29): auto_addr has begun addressing the bus (it just emitted auto_addr:start and
        # will assign the box to 0x01 via 0xa0). Wait BOX_CONNECT_GATE_DELAY for that assign + the box's
        # ~9.5s slave-MCU wake, THEN start the connect probe, so box.py probes a box that is assigned and
        # awake (and does not contend with / starve the assign). One-shot via _probe_gated.
        if self._probe_gated:
            return
        self._probe_gated = True
        self.reactor.register_callback(
            self._deferred_probe, self.reactor.monotonic() + self.BOX_CONNECT_GATE_DELAY)

    def _probe_fallback(self, eventtime):
        # If auto_addr:start never fired (e.g. no motor_control on a non-Hi config), probe anyway so the
        # box is not left unprobed forever. No-op if the auto_addr:start path already launched the probe.
        if not self._probe_gated:
            self._probe_gated = True
            logging.info("box(open): auto_addr:start not seen in %.0fs -- probing anyway (fallback)",
                         self.PROBE_FALLBACK_DELAY)
            self._deferred_probe(eventtime)
        return self.reactor.NEVER

    # Max time the box probe will hold off for the motor bus window before probing anyway. The stock
    # motor micro-sequence is ~2.4s; even a fully-contended 4-attempt cold enumerate + configure sweep
    # is a few seconds. This ceiling (well above that, well below PROBE_FALLBACK_DELAY) guarantees a
    # WEDGED motor probe cannot stall the box connect forever -- the box proceeds once it elapses.
    MOTOR_BUS_GATE_MAX_S = 30.0

    def _motor_bus_busy(self):
        # True while motor_control is actively enumerating/configuring the FOC servos on the shared
        # 0xF7 bus (motor_control.bus_owned). BOUNDED: once _motor_gate_deadline elapses we stop
        # deferring even if the flag is somehow still set (wedged probe) -- the box must always be
        # able to make progress. Absent motor_control (non-Hi config) -> not busy, probe immediately.
        mc = self.printer.lookup_object("motor_control", None)
        if mc is None or not getattr(mc, "bus_owned", False):
            return False
        now = self.reactor.monotonic()
        if self._motor_gate_deadline is None:
            self._motor_gate_deadline = now + self.MOTOR_BUS_GATE_MAX_S
        if now >= self._motor_gate_deadline:
            logging.warning("box(open): motor_control still owns the bus after %.0fs -- probing "
                            "anyway (motor probe may be wedged)", self.MOTOR_BUS_GATE_MAX_S)
            return False
        return True

    def _deferred_probe(self, eventtime):
        # Runs as a reactor callback (post-ready, no assert_no_pause), so the blocking
        # get_box_state reads are legal here. Probe every not-yet-connected box; for each that
        # answers, run the connect-init burst (which reads the uniid and emits
        # box:device_present so auto_addr can enroll it). Re-arm for any box still silent, up to
        # PROBE_RETRY_MAX, so a single contended-boot None does not permanently skip the enroll.
        #
        # BUS-OWNERSHIP GATE (B1, 2026-06-30): defer the whole 0x01-0x04 0x0a scan while the motor
        # probe owns the bus, so our scan never interleaves with the directed servo reads. Re-arm a
        # short retry (NOT a busy-wait: returns to the reactor) and try again -- bounded by
        # _motor_bus_busy's own deadline, so a wedged motor probe can't gate the box forever.
        # H4 latch (2026-07-03): this probe instance is now RUNNING; a new BOX_SET_PRE_LOADING
        # re-arm request may latch again from here on. Cleared before the motor-busy deferral so
        # the deferral's own re-registration is the single continuation.
        self._ui_probe_rearm_pending = False
        if self._motor_bus_busy():
            self.reactor.register_callback(
                self._deferred_probe,
                self.reactor.monotonic() + self.PROBE_RETRY_DELAY)
            return self.reactor.NEVER
        self._probe_attempts += 1
        for addr in range(ADDR_BOX_MIN, self.box_count + 1):
            if addr in self._connected:
                continue
            # BOX-CONNECT F1 (2026-06-29): wake-sized 12s single-shot (NO retry -> no bus_lock hog).
            # Gated to run AFTER auto_addr's 0xa0 assign + the ~9.5s box wake (see _on_auto_addr_start_probe).
            st = self.action.get_box_state(addr, timeout=12.0)
            if st is not None:
                self.online[addr] = st
                logging.info("box(open): box 0x%02x online, state=%s (probe attempt %d)",
                             addr, st["raw"], self._probe_attempts)
                # CFS-CONNECT FIX (2026-06-08, cfs_open_notconnecting_diagnosis, SECONDARY):
                # a box that answers get_box_state is only at 0x1a1f (feeding); the stock
                # connect-init burst advances it to 0x1a20 (loaded) AND reads the uniid for the
                # auto_addr seed. Run it now and mark the box connected so we don't re-init it.
                self._connect_init(addr)
                self._connected.add(addr)
                # Start the continuous idle 0x0a poll once the first box is connected, so the box
                # can deliver async insert events (and the panel state stays live). Armed once.
                if not self._polling_started:
                    self._polling_started = True
                    self.reactor.register_callback(
                        self._poll_box_state,
                        self.reactor.monotonic() + self.POLL_INTERVAL)
        # Anyone still not connected? Re-arm a bounded retry rather than giving up on one None.
        remaining = [a for a in range(ADDR_BOX_MIN, self.box_count + 1)
                     if a not in self._connected]
        if remaining and self._probe_attempts < self.PROBE_RETRY_MAX:
            # Re-arm via a reactor timer PROBE_RETRY_DELAY later (NOT a busy-wait: this callback
            # returns to the reactor; the next attempt is a fresh callback).
            self.reactor.register_callback(
                self._deferred_probe,
                self.reactor.monotonic() + self.PROBE_RETRY_DELAY)
            return self.reactor.NEVER
        # Terminal: either all boxes connected, or we exhausted PROBE_RETRY_MAX. Report once.
        found = len(self._connected)
        if found:
            self.gcode.respond_info("box(open): %d CFS box(es) online" % found)
        else:
            self.gcode.respond_info("box(open): no CFS boxes responding (bus idle)")
            logging.info("box(open): gave up after %d probe attempts -- no box answered "
                         "get_box_state; auto_addr enroll seed not sent", self._probe_attempts)
        return self.reactor.NEVER

    def _poll_box_state(self, eventtime):
        """Continuous idle box-state poll (self-re-arming reactor callback, ~POLL_INTERVAL s).
        The 0xF7 bus is host-initiated: the box delivers its async insert event (0x0a status 0x30)
        ONLY as the status byte of a reply to a host 0x0a poll, so without this loop an idle insert
        never reaches the host. Each tick reads 0x0a for every connected box, refreshes self.online,
        and routes any insert event through _check_insert_event (which re-reads 0x02/0x03 into
        self.slots for the panel). NEVER raises (logged + swallowed) and ALWAYS re-arms, so one bad
        read cannot kill the poll. Blocking reads are legal here -- reactor callback, post-ready, no
        assert_no_pause (same context as _deferred_probe). serial_485's bus lock serializes access,
        so this coexists safely with load/unload ops and the auto_addr heartbeat."""
        try:
            for addr in sorted(self._connected):
                st = self.action.get_box_state(addr)
                if st is not None:
                    self.online[addr] = st
                    self._check_insert_event(addr, st)
        except Exception:
            logging.exception("box(open): _poll_box_state tick failed (non-fatal)")
        # Re-arm the next tick (self-perpetuating; mirrors the probe-retry idiom).
        self.reactor.register_callback(self._poll_box_state,
                                       self.reactor.monotonic() + self.POLL_INTERVAL)
        return self.reactor.NEVER

    def _connect_init(self, addr):
        # Stock connect-init burst, wire-faithful to the stock connect against box addr 0x01.
        # Per cfs_insert_load_20260620_stockcap (the DEFINITIVE pre-load ownership decode), the
        # stock order is:
        #   0x04 0001   SET_BOX_MODE enter-feed   ([mode=0x00][channel=0x01])
        #   0x14        GET_VERSION_SN            (RX SN string)
        #   0x0d 0001   SET_PRE_LOADING data 00 01  (begin/enable)              \
        #   0x08 00     GET_HARDWARE_STATUS ch=0  (RX 01)                        | _run_preload_sequence
        #   0x0d 0f01   SET_PRE_LOADING data 0f 01  (phase 1)                    | (single-owner,
        #   0x08 00     GET_HARDWARE_STATUS ch=0  (RX 01)   <-- STOCK SENDS THIS | guarded, once/box)
        #   0x0d 0f02   SET_PRE_LOADING data 0f 02  (phase 2, ~39 s settle)     /
        # This is the startup init that advances the box state word 0x1a1f (feeding) ->
        # 0x1a20 (loaded). NOTE: this module adds NO heartbeat timer -- the continuous
        # 0xa1/0xa2 heartbeat is auto_addr's job (the PRIMARY motor_control fix), not box.py's.
        # BOOT-SAFE: this runs inside _deferred_probe, a deferred reactor callback (post-ready,
        # pause allowed) -- no blocking I/O is moved into klippy:ready. SILENT-CFS TOLERANT:
        # every action method below returns None/False on no-response and BoxAction._send
        # swallows transport exceptions, so a box that goes quiet mid-burst never crashes klippy.
        # The SET_PRE_LOADING data payloads (0001 / 0f01 / 0f02) are sent via the
        # GENERALIZED set_pre_loading(addr, mask, phase) helper (change (E), 2026-06-20) so the
        # exact connect-init wire pairs are reproduced through the typed primitive: [00][01] init,
        # [0f][01] 4-slot phase 1, [0f][02] 4-slot phase 2. Revert: delete this method and the
        # _connect_init(addr) call in _deferred_probe.
        try:
            self.action.enter_feed_mode(addr)                      # 0x04 0001
            sn = self.action.get_version_sn(addr)                  # 0x14
            # SINGLE-OWNER PRE-LOAD (2026-06-21, cfs.preload-ownership-fix.md): the full startup
            # cal sequence (0x0d 0001 -> 0x08 -> 0x0d 0f01 -> 0x08 -> 0x0d 0f02, phase 2 ~39 s) is
            # now run by _run_preload_sequence, which is guarded so it executes EXACTLY ONCE per box
            # and cannot be raced by the touchscreen's BOX_SET_PRE_LOADING calls. This replaces the
            # prior inline burst, which (a) OMITTED the 0x08 hw-status poll between 0f01 and 0f02
            # that stock sends, and (b) had no idempotency guard. _connect_init owns the pre-load
            # (matches stock's autonomous .so connect path); cmd_BOX_SET_PRE_LOADING is now a guarded
            # no-op. hw = the 0x08 reply captured DURING the sequence (first poll), for the log line.
            hw = self._run_preload_sequence(addr)
            st2 = self.action.get_box_state(addr)
            if st2 is not None:
                self.online[addr] = st2
            # CONNECT-TIME SLOT READ (2026-06-21, cfs.insert-event-slot-state.protocol-decode.md):
            # read the WHOLE bank once -- 0x02 READ_MATERIAL [0x0f] + 0x03 READ_REMAIN [0x0f] --
            # so a spool already in the box at boot populates the touchscreen. This is the LAST step
            # of the stock connect handshake (stock fires the all-slot 0x02/0x03 pair right here,
            # after enum/0x06/0x04/0x0d/0x08/0x14). Allow ~11 s on the 0x02 reply (box scans all 4
            # bays); read_material/read_remain are silent-CFS tolerant (return None). Boot-safe:
            # _connect_init runs in the deferred (pause-legal) probe callback, so blocking reads are
            # fine here. Revert: delete these two lines + the _ingest_slot_reads helper.
            mat_all = self.action.read_material(addr, 0x0F, timeout=15.0)  # 0x02 [0x0f] ~11s all-bay scan
            rem_all = self.action.read_remain(addr, 0x0F, timeout=15.0)    # 0x03 [0x0f] one byte per slot
            self._ingest_slot_reads(mat_all, rem_all)
            # SEED FIX (2026-06-08, Candidate C of the 0xa3 timeout/contention race): read the
            # 12-byte uniid via the addressing-layer 0xa3 GET_ADDR_TABLE and hand it to auto_addr
            # via the `box:device_present` event so auto_addr can enroll slot `addr` (mapped +
            # online) WITHOUT having to win its own contended cold-boot 0xa3 race -- which lets the
            # 0xa2 ONLINE_CHECK heartbeat finally fire against the box. We use box.py's create_connect
            # (to=2.0) which the box DOES answer (~2 s slow-boot reply lands inside 2 s). This is one
            # extra boot-time 0xa3 on a box we have ALREADY proven present; it runs after the
            # connect-init burst so it does not perturb the state-word advance. If the read is silent
            # we still emit with an empty uniid (auto_addr seeds mapped so 0xa2 fires; the uniid is
            # refreshed on the next successful read). Revert: drop this block + the send_event.
            uniid = self.action.create_connect(addr)               # 0xa3 GET_ADDR_TABLE (to=2.0)
            uniid_list = list(uniid) if uniid else []
            try:
                self.printer.send_event("box:device_present", addr, uniid_list)
            except Exception:
                logging.exception("box(open): box:device_present emit failed (non-fatal)")
            logging.info("box(open): box 0x%02x connect-init done sn=%s hw=%s state=%s uniid=%s",
                         addr, sn, ("0x%02x" % hw) if hw is not None else None,
                         st2["raw"] if st2 is not None else None,
                         bytes(uniid_list).hex() if uniid_list else "no-resp")
        except Exception:
            # Never let a startup-init hiccup take down klippy; the box simply stays at
            # whatever state it reached. The PRIMARY heartbeat fix keeps it enrolled.
            logging.exception("box(open): connect-init for 0x%02x failed (non-fatal)", addr)

    def _run_preload_sequence(self, addr):
        """Run the FULL stock startup pre-load cal ONCE per box, atomically (single-owner).

        Wire (STOCK-FIDELITY, 2026-06-22 stock-capture comparison -- supersedes the earlier 0f02
        model): the stock pre-load is TWO 0x0d frames only, NO 0f02 (0f02 is in NO stock capture --
        baseline/insert/toolchange/boot):
          0x0d 0001   begin/enable          (set_pre_loading mask=0x00 phase=0x01)
          0x08 00     GET_HARDWARE_STATUS    -> RX 01
          0x0d 0f01   phase 1                (set_pre_loading mask=0x0f phase=0x01)
          0x08 00     GET_HARDWARE_STATUS    -> RX 01
        Each 0x0d ACKs with status 0x00 (frame f70103000d9e). After 0f01 the box settles ON ITS OWN
        from the active state (0x0a status 0x16/d3=0x04 -- stock's normal boot state, NOT a wedge) to
        the idle/ready state (status 0x00) that inserts cal from. The old code appended a fabricated
        0x0d 0f02 (mask 0x0f phase 2) that the box NAKed (0x16) and that HELD the box active so it
        never settled and inserts never latched; that step is removed (see the body + CHANGELOG).

        SINGLE-OWNER GUARD: returns immediately if this addr's pre-load is already done OR in
        flight, so (a) connect-loop re-iterations, (b) a second _connect_init, and (c) the
        touchscreen's BOX_SET_PRE_LOADING gcode (which is now a no-op that defers to this) can
        never inject a 0x0d mid-sequence or re-run the cal. The inflight flag is held across the
        whole ~39 s settle; _preload_done is set only on a clean run so a failed/partial pre-load
        can be retried by a later connect attempt. Returns the first 0x08 hw-status byte (or None)
        for the connect-init log line. Caller (or this method) holds no extra lock -- correctness
        comes from the reactor being single-threaded plus these flags; serial_485's bus lock
        serializes the individual sends.

        Reactor-safe: runs only from _connect_init (deferred probe callback) or the gcode handler,
        both pause-legal. NEVER call at import."""
        if self._preload_done.get(addr) or self._preload_inflight.get(addr):
            logging.info("box(open): pre-load on 0x%02x skipped (already %s)", addr,
                         "done" if self._preload_done.get(addr) else "in flight")
            return None
        # H4 belt-and-suspenders (2026-07-03): NO preload frames while the motor enumerate owns
        # the bus, regardless of which caller reached this point. The 2026-07-01 boot proved a
        # preload inside the motor window parks the servo reads for seconds. Callers all have
        # their own deferral paths; refusing here is always safe (a later connect attempt retries).
        if self._motor_bus_busy():
            logging.info("box(open): pre-load on 0x%02x deferred -- motor enumerate owns the bus",
                         addr)
            return None
        self._preload_inflight[addr] = True
        hw = None
        try:
            # 0x0d 0001 begin/enable (init pair). Stock's begin-ACK lands at ~0.98 s (not instant),
            # so give it a 2 s timeout (stock used to=2) -- the 0.1 s default would time the ACK out
            # and fire the following 0x08 before the box confirms the begin.
            if not self.action.set_pre_loading(addr, 0x00, 0x01, timeout=2.0):          # 0x0d 0001
                logging.warning("box(open): pre-load 0x0d 0001 (begin) NOT ACKed on 0x%02x", addr)
            hw = self.action.get_hardware_status(addr, 0x00)                            # 0x08 00
            # 0x0d 0f01 phase 1. Stock ACKs this in ~0.07 s, so a 5 s ceiling is ample; only phase 2
            # (0f02) genuinely needs the ~39 s settle. Capping phase 1 lower means a box that goes
            # silent at phase 1 cannot park the bus_lock for the full 90 s. Status-00 ACK enforced.
            if not self.action.set_pre_loading(addr, 0x0F, 0x01, timeout=5.0):          # 0x0d 0f01
                logging.warning("box(open): pre-load 0x0d 0f01 (phase 1) NOT ACKed on 0x%02x", addr)
            self.action.get_hardware_status(addr, 0x00)                                # 0x08 00 (stock)
            # STOCK-FIDELITY FIX (2026-06-22, stock-capture comparison): the pre-load is 0x0d 0001 +
            # 0x0d 0f01 ONLY. STOCK NEVER SENDS 0x0d 0f02 -- it is absent from EVERY stock capture
            # (cfs_stock_cfs_baseline, cfs_stock_insert_allslots, cfs_stock_toolchange, cfs_stockboot).
            # The fabricated "0f02 phase-2 ~39 s settle" was a decode error. The box replies to 0f02
            # with status 0x16/0x03 and is left in the ACTIVE scan state (0x0a frame-status 0x16,
            # d[3]=0x04). That active state is STOCK'S NORMAL boot/active state (548x in cfs_stockboot,
            # NOT a wedge), but stock RELAXES out of it to the settled idle state it inserts cal from
            # (frame-status 0x00, d[3]=0x00); the open box, held by 0f02, never relaxed, so an insert
            # fired a 0x30 but never latched ("insert does nothing"). After 0f01 the box settles to
            # status 0x00 on its own (controller-internal), exactly as the stock baseline shows, so we
            # STOP here. Revert: re-add set_pre_loading(addr, 0x0F, 0x02, timeout=CONNECT_PRELOAD_TIMEOUT).
            self._preload_done[addr] = True
            logging.info("box(open): pre-load complete on 0x%02x (0x0d 0001 + 0f01; no 0f02, "
                         "stock-fidelity -- box settles to idle status 0x00 on its own)", addr)
            return hw
        finally:
            self._preload_inflight[addr] = False

    # ---- slot presence cache (insert-event + connect slot-read, 2026-06-21) ----
    def _ingest_slot_reads(self, material, remain, slot_mask=0x0F):
        """Parse a 0x02 READ_MATERIAL ASCII map and/or a 0x03 READ_REMAIN byte list into
        self.slots[idx] for the slots covered by slot_mask. Tolerant of None (silent CFS) on
        EITHER input -- only the slots it can determine are touched; others are left as-is.

        0x02 ASCII: 'A:unknown;B:none;C:none;D:none;' -- token after the ':' per channel A..D.
          'none' (empty/case-insensitive) => absent; anything else ('unknown'/a label) => present.
        0x03 bytes: one per requested slot, in A..D order over the bits set in slot_mask. 0x00 =
          empty, 0xff = not-in-mask sentinel (ignore), any other value = present, value = remain%.

        Precedence mirrors cmd_BOX_CHECK_MATERIAL_REFILL: remain (0x03) is the primary presence
        signal, material (0x02) the fallback/identity. Both feed the SAME self.slots entry.
        Returns the set of tool indices whose state was updated (for logging)."""
        updated = set()
        # ---- material map (0x02) -> per-channel token by position A=0,B=1,C=2,D=3 ----
        mat_tokens = {}
        if material:
            for field in material.split(";"):
                field = field.strip()
                if not field or ":" not in field:
                    continue
                name, _, tok = field.partition(":")
                name = name.strip().upper()
                if name in ("A", "B", "C", "D"):
                    mat_tokens[ord(name) - ord("A")] = tok.strip()
        # ---- remain bytes (0x03) -> per-channel byte over the bits set in slot_mask ----
        # POSITIONAL FIX (2026-07-03): the wire reply is 4 bytes POSITIONAL with 0xff sentinels
        # for not-selected slots (read_remain docstring: mask 0x01 -> RX '64 ff ff ff', slot A at
        # INDEX 0). The old consuming loop indexed remain[ri] in mask-bit order, which mis-read
        # masks 0x02/0x04/0x08 (it took slot A's 0xff sentinel for slot B, masked only by the
        # 0xff skip below). Index positionally when the reply is the full 4 bytes; fall back to
        # the compacted (one byte per selected slot) reading only for short replies. CAVEAT
        # (review L2): a TRUNCATED positional reply can misattribute bytes on that fallback;
        # the documented wire is always 4 positional bytes, so the fallback only sees shear.
        rem_bytes = {}
        if remain is not None:
            sel = [idx for idx in range(4) if slot_mask & (1 << idx)]
            if len(remain) >= 4:
                for idx in sel:
                    rem_bytes[idx] = remain[idx]
            else:
                for ri, idx in enumerate(sel):
                    if ri < len(remain):
                        rem_bytes[idx] = remain[ri]
        # ---- merge into self.slots for every slot we have a signal for ----
        for idx in range(4):
            if not (slot_mask & (1 << idx)):
                continue
            present = None
            remain_val = -1
            rb = rem_bytes.get(idx)
            if rb is not None and rb != 0xFF:           # 0xff = not-reported sentinel, skip
                present = (rb != 0x00)
                remain_val = int(rb)
            tok = mat_tokens.get(idx)
            material_val = "-1"
            if tok is not None:
                tok_present = (tok.lower() != "none" and tok != "")
                if present is None:                     # no remain signal -> use material
                    present = tok_present
                if tok_present:
                    material_val = tok
            if present is None:
                continue                                # no signal for this slot this read; leave cache
            self.slots[idx] = {"present": bool(present),
                               "material": material_val if present else "-1",
                               "remain": remain_val if present else -1}
            updated.add(idx)
        return updated

    def _on_insert_event(self, addr, st):
        """Handle a 0x0a reply that carried a status-0x30 UPDATE_STATE async push at the COMPLETION
        phase (data[0]==0x03; gated by get_box_state's insert_event). The event carries NO slot id
        (cfs.insert-event-slot-state.protocol-decode.md), so we must determine the changed slot by
        re-reading.

        BYTE-FIDELITY (2026-06-21, blocking review [1]): stock re-reads each slot with a SINGLE-BIT
        mask (one 0x02[0x01]/0x03[0x01] pair per slot -- wire `0104ff0201`/`0104ff0301` for T1,
        0x02/0x03 for T2, etc.), NOT a single 0x0f all-slot superset. We replicate that wire form:
        iterate the 4 single-bit masks (0x01,0x02,0x04,0x08) and fold each per-slot read into the
        cache. _ingest_slot_reads already handles a single-bit mask (the refill handler's per-channel
        read uses exactly this path, and the harness covers 'targeted T1 mask 0x01'). The net cache
        result equals the old 0x0f read; only the wire frames now match stock byte-for-byte.

        NEVER raises (logged + swallowed): an unknown/unsupported event must not abort a handler or
        touch the UNLOAD/retrude path. Returns the set of updated tool indices."""
        updated = set()
        try:
            for idx in range(4):
                slot_mask = 1 << idx           # 0x01,0x02,0x04,0x08 -- one slot per read, wire-form
                mat = self.action.read_material(addr, slot_mask, timeout=2.0)  # 0x02 [single-bit] ~0.1s reply
                rem = self.action.read_remain(addr, slot_mask, timeout=2.0)    # 0x03 [single-bit] ~0.1s reply
                updated |= self._ingest_slot_reads(mat, rem, slot_mask)
            logging.info("box(open): insert-event addr=0x%02x phase=%s -> slots %s now %s",
                         addr, st.get("event_phase") if st else None,
                         sorted(updated), {i: self.slots.get(i) for i in sorted(updated)})
            return updated
        except Exception:
            logging.exception("box(open): _on_insert_event 0x%02x failed (non-fatal)", addr)
            return updated

    def _check_insert_event(self, addr, st):
        """If a get_box_state result `st` reports the 0x30 insert event, do the presence re-read.
        No-op for any other status (including unknown ones -- log at debug, do not crash). This is
        the single hook the synchronous 0x0a issue sites call after reading box state. It does NOT
        gate or alter load/unload/refill logic -- it only refreshes self.slots for the panel.

        INSERT-CAL STALL (2026-06-21, cfs.insert-cal-choreography decode): also detect the
        open-box-only wedge (STATUS 0x16 + data[3]==0x04 -- the box stuck mid-cal, never reaching
        the phase-03 completion edge). This is a BOX-INTERNAL stall, NOT a missing host feed (the
        cal feed is controller-internal; the wire shows ZERO host feed frames during cal). We do
        NOT drive a motor here -- the safe, correct action is to SURFACE it once per stall edge so
        the operator/panel sees 'box stalled mid-cal, bench investigation needed' instead of a
        silent empty panel. _note_cal_stall is edge-triggered + never raises."""
        if not st:
            return
        self._note_cal_stall(addr, st)
        if not st.get("insert_event"):
            return
        self._on_insert_event(addr, st)

    def _note_cal_stall(self, addr, st):
        """Edge-triggered diagnostic for the open-box insert-cal wedge (STATUS 0x16/d3=0x04).
        Logs + records once per stall edge (so the ~1 Hz poll does not spam), clears on recovery.
        NEVER raises and NEVER drives the bus -- it is pure observation. WHY NO HOST FEED HERE:
        all three insert-cal decodes (state-machine / feeder-ops / host-trigger) agree the stall is
        upstream of any host op -- stock sent zero box feed frames during cal (controller-internal),
        and the 0x81/0x82 0x11/0x0c ops are the X/Y FOC MOTION servos' stall-arm preamble, NOT a
        filament feeder (they enumerated as motor IDs at connect + took 106 FOC PID reads). Replaying
        them 'will NOT fix insert' (feeder-ops decode) and driving the toolhead motion servos from a
        box poll callback is out of box.py's lane and unsafe. What actually un-sticks the box (its
        own pre-cal RFID/material state, a mechanical detect, or a firmware difference vs stock) is
        NOT YET PINNED FROM THE WIRE -> escalated to cre-protocol-decoder / a bench capture."""
        try:
            if self._in_retract:
                # During a retract the state LATCHES to 0x16/d3=0x04 too (empty-slot NAK / retract in
                # progress), NOT an insert-cal -- the retract handler owns that meaning. Don't track.
                self._cal_stall_since.pop(addr, None)
                return
            active = bool(st.get("cal_stalled"))   # 0x16 + d[3]=0x04 = active/cal (NORMAL transiently)
            now = self.reactor.monotonic()
            if not active:
                # Settled (or any non-active state). Clear the timer; one-shot recovery log only if we
                # had previously warned about a persistent non-settle.
                if self._cal_stalled.get(addr):
                    self._cal_stalled[addr] = False
                    logging.info("box(open): box 0x%02x settled out of the active/cal state (raw=%s)",
                                 addr, st.get("raw"))
                self._cal_stall_since.pop(addr, None)
                return
            since = self._cal_stall_since.get(addr)
            if since is None:
                self._cal_stall_since[addr] = now      # entered active -- start the timer, no warning
                return
            if (now - since) >= self.CAL_STALL_WARN_S and not self._cal_stalled.get(addr):
                self._cal_stalled[addr] = True
                logging.warning(
                    "box(open): box 0x%02x has NOT settled (0x0a status 0x16/d3=0x04 for >%ds, "
                    "raw=%s) -- stuck in the active/cal state, never reaching idle status 0x00. A "
                    "cold power-cycle clears a genuinely stuck box.",
                    addr, int(self.CAL_STALL_WARN_S), st.get("raw"))
                try:
                    self.gcode.respond_info(
                        "box(open): CFS box 0x%02x has not finished initializing (still busy after "
                        "%ds). If inserts do not register, cold power-cycle the printer."
                        % (addr, int(self.CAL_STALL_WARN_S)))
                except Exception:
                    pass
        except Exception:
            logging.exception("box(open): _note_cal_stall 0x%02x failed (non-fatal)", addr)

    # ---- param helpers ----
    def _addr(self, gcmd):
        # The CONTROLLER bus address. Defaults to self.box_addr (config box_addr, default 1).
        # *** SINGLE-CONTROLLER ADDRESSING: this is the controller addr (0x01 on the Hi), NOT the
        # slot -- the slot is the data-byte bitmask resolved by _channel_from_gcmd(). See the
        # wire-pinned comment in __init__ (box_addr) before changing this to per-channel. ***
        a = gcmd.get_int("ADDR", gcmd.get_int("NUM", self.box_addr),
                         minval=ADDR_BOX_MIN, maxval=ADDR_BOX_MAX)
        # NEVER return None: a console BOX_SET_PRE_LOADING / BOX_INFO_REFRESH whose NUM= resolves to
        # None otherwise flows a None addr into _send -> bytes([None, ...]) -> TypeError -> klippy
        # SHUTDOWN (observed 2026-06-21, key60 Internal error -> invoke_shutdown). Fall back to the
        # controller addr so a malformed/argless invocation is a safe no-op, not a crash.
        return a if a is not None else (self.box_addr if self.box_addr is not None else ADDR_BOX_MIN)

    def _pf(self, key, default=None, cast=float):
        """Read a [box] config value (stored as a string in self.params) and cast it.
        Returns default if absent/unparseable. SAFETY: motion values come from here; a
        missing one falls back to default rather than crashing mid-move.
        CASE-FOLD FIX (2026-06-20, BUG 1): params keys are stored lowercased (configparser
        lowercases option names), so lower-case the lookup key here -- callers pass the
        mixed-case box.cfg spelling (e.g. 'Tn_retrude') and must still resolve."""
        raw = self.params.get(key.lower())
        if raw is None:
            return default
        try:
            # config strings may carry an inline '#comment'; take the leading token.
            return cast(str(raw).split("#")[0].strip())
        except Exception:
            return default

    def _channel_from_gcmd(self, gcmd):
        """Resolve the active channel (slot bitmask) from a gcmd. Accepts CHANNEL=0xNN (a raw
        bitmask), TNN=T<idx>... (e.g. T1A -> index 1), or TOOL=<idx>. Falls back to the wrapper's
        current channel. SAFETY: an unparseable TNN does NOT guess -- it raises command_error so
        the operator sees it rather than feeding a wrong slot."""
        ch = gcmd.get_int("CHANNEL", None)
        if ch is not None:
            channel_to_tool(ch)  # validates it is a single slot bit (raises if not)
            self._cur_channel = ch
            return ch
        tool = gcmd.get_int("TOOL", None)
        if tool is not None:
            self._cur_channel = tool_to_channel(tool)
            return self._cur_channel
        tnn = gcmd.get("TNN", None)
        if tnn:
            # C2 (2026-06-25 wire re-review): the SLOT is the trailing [A-D] letter, NOT the
            # box-number digit. 'T1A'/'T1B'/'T1C' all share digit '1' (box 1); the slot is the
            # letter A/B/C/D -> 0-based idx 0/1/2/3. Parsing the digit fed EVERY T1x to slot 2
            # (tool_to_channel(1)=0x2); only T1B was right by coincidence.
            #   T1A -> A -> 0 -> 0x1 (slot 1)    T1C -> C -> 2 -> 0x4 (slot 3)
            #   T1B -> B -> 1 -> 0x2 (slot 2)    T1D -> D -> 3 -> 0x8 (slot 4)
            letter = tnn.strip().upper()[-1:]
            if "A" <= letter <= "D":
                self._cur_channel = tool_to_channel(ord(letter) - ord("A"))
                return self._cur_channel
            # Fallback: a bare numeric Tn (print gcode T0/T1/T2, no slot letter) -- the digit IS
            # the 0-based tool index (T0->0x1, T1->0x2, T2->0x4, T3->0x8).
            digits = "".join(c for c in tnn if c.isdigit())
            if digits == "":
                raise gcmd.error("BOX: cannot parse channel from TNN=%r" % (tnn,))
            self._cur_channel = tool_to_channel(int(digits[0]))
            return self._cur_channel
        return self._cur_channel

    def _slot_mask_from_gcmd(self, gcmd, default=0x0F):
        """Resolve a SLOT BITMASK from a gcmd for the slot-mask-aware reads (0x02 READ_MATERIAL /
        0x03 READ_REMAIN / 0x0d SET_PRE_LOADING per-slot re-arm). These box.cfg BOX_INFO_REFRESH
        primitives pass the slot in NUM= (NOT a controller addr -- on the Hi the controller is always
        0x01; see _addr). Resolution order (most explicit first):
          - CHANNEL=0xNN : a raw single-slot bitmask (validated)
          - TOOL=<idx>   : 0-based tool index 0..3 -> bit 1<<idx
          - TNN=T<idx>.. : e.g. T1A -> tool index 1 -> bit
          - NUM=<n>      : the slot the touchscreen passes. 1-based slot index (NUM=1 -> 0x01,
                           NUM=2 -> 0x02, NUM=3 -> 0x04, NUM=4 -> 0x08), matching the box.cfg wire
                           form (e.g. BOX_INFO_REFRESH slot B = NUM 2 -> 0d 0202). NUM=0x0f = the
                           explicit all-slot mask; NUM=8 = an explicit single-slot mask (slot D).
        Returns `default` (all-slot 0x0f) when nothing slot-selecting is present (the bare
        BOX_GET_FILAMENT_SENSOR_STATE all-slot form). NEVER returns 0 (would address no slot).

        NUM convention note: 1..4 is read as a 1-BASED SLOT INDEX (not a raw bitmask), so NUM=4
        means slot D (0x08), NOT bitmask 0x04. Values > 4 that are a single-slot bit (0x08) or the
        all-slot mask (0x0f) are taken as the raw mask. NUM=2 -> 0x02 under both readings (the audit
        canonical case)."""
        ch = gcmd.get_int("CHANNEL", None)
        if ch is not None:
            channel_to_tool(ch)            # validate single-slot bit (raises if not)
            return ch
        tool = gcmd.get_int("TOOL", None)
        if tool is not None:
            return tool_to_channel(tool)
        tnn = gcmd.get("TNN", None)
        if tnn:
            # BOX-5 (2026-06-29 logic review): the SLOT is the trailing [A-D] letter, NOT the
            # box-number digit -- the same C2 fix already applied to _channel_from_gcmd. Parsing the
            # digit fed every T1x to slot 2 (0x02), so 0x02 READ_MATERIAL / 0x03 READ_REMAIN / 0x0d
            # per-slot re-arm read/armed the WRONG physical slot. T1A->A->0->0x1, T1B->B->1->0x2,
            # T1C->C->2->0x4, T1D->D->3->0x8.
            letter = tnn.strip().upper()[-1:]
            if "A" <= letter <= "D":
                return tool_to_channel(ord(letter) - ord("A"))
            # Fallback: a bare numeric Tn (no slot letter) -- the digit is the 0-based tool index.
            digits = "".join(c for c in tnn if c.isdigit())
            if digits == "":
                raise gcmd.error("BOX: cannot parse slot from TNN=%r" % (tnn,))
            return tool_to_channel(int(digits[0]))
        num = gcmd.get_int("NUM", None)
        if num is not None:
            if 1 <= num <= 4:
                return 1 << (num - 1)       # 1-based slot index: NUM=2 -> 0x02, NUM=4 -> 0x08
            if num == 0x0F:
                return 0x0F                 # explicit all-slot mask
            if num in (0x08,):
                return num                  # explicit single-slot mask > 4 (slot D)
            raise gcmd.error("BOX: NUM=%r is not a slot (expect 1..4 or the 0x08/0x0f mask)" % (num,))
        return default

    # ================= simple RS485 query handlers =================
    def cmd_BOX_CREATE_CONNECT(self, gcmd):
        a = self._addr(gcmd)
        uid = self.action.create_connect(a)
        gcmd.respond_info("BOX_CREATE_CONNECT 0x%02x -> %s" % (a, uid.hex() if uid else "no-resp"))

    def cmd_BOX_GET_BOX_STATE(self, gcmd):
        a = self._addr(gcmd)
        st = self.action.get_box_state(a)
        if st is None:
            gcmd.respond_info("BOX_GET_BOX_STATE 0x%02x -> NO RESPONSE" % a)
        else:
            name = "LOADED" if st["loaded"] else ("FEEDING" if st["feeding"] else "0x%s" % st["raw"])
            gcmd.respond_info("BOX_GET_BOX_STATE 0x%02x -> %s (raw %s)" % (a, name, st["raw"]))

    def cmd_BOX_GET_HARDWARE_STATUS(self, gcmd):
        a = self._addr(gcmd)
        ch = gcmd.get_int("CHANNEL", 0x00, minval=0, maxval=255)
        flag = self.action.get_hardware_status(a, ch)
        gcmd.respond_info("BOX_GET_HARDWARE_STATUS 0x%02x ch=0x%02x -> %s"
                          % (a, ch, ("0x%02x" % flag) if flag is not None else "NO RESPONSE"))

    def cmd_BOX_GET_BUFFER_STATE(self, gcmd):
        a = self._addr(gcmd)
        # buffer nodes are 0x81+; let the operator pass the channel to target the right node
        ch = self._channel_from_gcmd(gcmd)
        buf = self.action.get_buffer_state(self.action.buffer_node_addr(ch))
        gcmd.respond_info("BOX_GET_BUFFER_STATE ch=0x%02x -> %s"
                          % (ch, ("empty" if buf["empty"] else buf["bytes"]) if buf else "NO RESPONSE"))

    def cmd_BOX_GET_FILAMENT_SENSOR_STATE(self, gcmd):
        # Bare all-slot 0x02 read (the status form). 0x02 is WIRE-CONFIRMED (not a candidate).
        a = self._addr(gcmd)
        s = self.action.get_filament_sensor_state(a)
        gcmd.respond_info("BOX_GET_FILAMENT_SENSOR_STATE 0x%02x -> %s" % (a, s or "NO RESPONSE"))

    def cmd_BOX_GET_RFID(self, gcmd):
        """BOX_GET_RFID (box.cfg BOX_INFO_REFRESH NUM=): the slot-material/RFID read. On the Hi this
        is func 0x02 with a slot bitmask (read_material). Resolve the slot from NUM/TNN/TOOL/CHANNEL,
        read it, fold into the slot cache (so the panel updates), and report. The COMMAND is
        wire-confirmed (0x02 slot-material); the RFID tag-LABEL byte decode out of the response is
        still pending a tagged-spool read -> 'unknown' = inserted-but-no-tag, a label = identified."""
        a = self._addr(gcmd)
        slot_mask = self._slot_mask_from_gcmd(gcmd)
        mat = self.action.read_material(a, slot_mask)
        rem = self.action.read_remain(a, slot_mask)   # fold remain too so presence is accurate
        updated = self._ingest_slot_reads(mat, rem, slot_mask)
        gcmd.respond_info("BOX_GET_RFID 0x%02x slot=0x%02x -> %s (slots updated: %s) "
                          "[label-decode pending]"
                          % (a, slot_mask, mat or "NO RESPONSE", sorted(updated)))

    def cmd_BOX_GET_REMAIN_LEN(self, gcmd):
        """BOX_GET_REMAIN_LEN (box.cfg BOX_INFO_REFRESH NUM=): per-slot remain read. On the Hi this
        is func 0x03 WITH a slot bitmask (read_remain, TX 0104ff03[slot]); the bare no-mask form was
        wrong. Resolve the slot from NUM/TNN/TOOL/CHANNEL, read it, fold into the slot cache. Falls
        back to the bare no-arg get_remain_len if the slot read returns nothing."""
        a = self._addr(gcmd)
        slot_mask = self._slot_mask_from_gcmd(gcmd)
        r = self.action.read_remain(a, slot_mask)
        if r is not None:
            updated = self._ingest_slot_reads(None, r, slot_mask)
            gcmd.respond_info("BOX_GET_REMAIN_LEN 0x%02x slot=0x%02x -> %s (slots updated: %s)"
                              % (a, slot_mask, r, sorted(updated)))
            return
        # Fallback: the bare no-mask form (boot-only sampling) -- report it raw, no cache fold.
        r2 = self.action.get_remain_len(a)
        gcmd.respond_info("BOX_GET_REMAIN_LEN 0x%02x slot=0x%02x -> %s (slot read silent; bare-form "
                          "fallback)" % (a, slot_mask, r2 if r2 is not None else "NO RESPONSE"))

    def cmd_BOX_GET_VERSION_SN(self, gcmd):
        a = self._addr(gcmd)
        v = self.action.get_version_sn(a) or self.action.version_info(a)
        gcmd.respond_info("BOX_GET_VERSION_SN 0x%02x -> %s" % (a, v or "NO RESPONSE"))

    def cmd_BOX_MEASURING_WHEEL(self, gcmd):
        a = self._addr(gcmd)
        w = self.action.measuring_wheel(a)
        gcmd.respond_info("BOX_MEASURING_WHEEL 0x%02x -> %s" % (a, w if w is not None else "NO RESPONSE"))

    def cmd_BOX_CTRL_CONNECTION_MOTOR_ACTION(self, gcmd):
        a = self._addr(gcmd)
        engage = gcmd.get_int("ENGAGE", gcmd.get_int("ACTION", 1), minval=0, maxval=1)
        ok = self.action.ctrl_motor(a, engage)
        gcmd.respond_info("BOX_CTRL_CONNECTION_MOTOR_ACTION 0x%02x engage=%d -> %s"
                          % (a, engage, "ok" if ok else "no-resp"))

    def cmd_BOX_CUT_STATE(self, gcmd):
        a = self._addr(gcmd)
        cs = self.action.cut_state(a)
        txt = "NO RESPONSE" if cs is None else ("OK (0x00)" if cs else "NOT-OK")
        gcmd.respond_info("BOX_CUT_STATE 0x%02x -> %s" % (a, txt))

    def cmd_BOX_SET_BOX_MODE(self, gcmd):
        a = self._addr(gcmd)
        mode = gcmd.get_int("MODE", 0, minval=0, maxval=255)
        ch = gcmd.get_int("CHANNEL", 0x00, minval=0, maxval=255)
        ok = self.action.set_box_mode(a, mode, ch)
        gcmd.respond_info("BOX_SET_BOX_MODE 0x%02x mode=0x%02x ch=0x%02x -> %s"
                          % (a, mode, ch, "ok" if ok else "no-resp"))

    def cmd_BOX_SET_PRE_LOADING(self, gcmd):
        # GUARDED NO-OP (2026-06-21, cfs.preload-ownership-fix.md). The startup pre-load cal is
        # owned by _connect_init -> _run_preload_sequence (matches STOCK, where the pre-load runs
        # autonomously inside the .so connect state machine and the BOX_SET_PRE_LOADING gcode does
        # not exist at all). The Hi touchscreen fires `BOX_SET_PRE_LOADING ACTION=OPEN
        # POWER_ON=ENABLE` 4x at boot. The OLD handler emitted legacy single-arm 0x0d frames
        # (0f00/0f01) that interleaved with _connect_init's sequence on the bus -> the box saw a
        # jumbled pre-load stream -> NAKed 0f02 (status 0x16) -> latched the 0x0a 0x16/d3=04 wedge.
        # So this handler MUST NOT emit conflicting 0x0d frames. Instead it defers to the
        # single-owner sequence, which is guarded: if the box is already pre-loaded (the normal
        # case once connect has run) or a pre-load is in flight, it is a harmless no-op; only if
        # connect somehow has NOT yet pre-loaded this box does it kick off the ONE full sequence.
        a = self._addr(gcmd)
        action = gcmd.get("ACTION", None)
        power_on = gcmd.get("POWER_ON", None)
        # ACTION=RUN (audit fix #7): the panel's per-slot "refresh / re-arm THIS slot" request. This is
        # NOT the boot single-owner self-check -- it is the per-slot pre-load 0x0d [slot_mask][0x02]
        # the box.cfg BOX_INFO_REFRESH chain fires (e.g. 0d 0202 for slot B). Resolve the slot from
        # NUM/TNN (NUM is the SLOT bitmask, NOT a controller addr) and send the per-slot arm. Do NOT
        # collapse this into the boot single-owner no-op (the old bug: once _preload_done was set, a
        # panel slot-refresh did nothing on the bus). The boot single-owner guards still own the
        # ACTION=OPEN / argless boot path below.
        # MOTOR-WINDOW + ENROLLMENT GATE (2026-07-03, H4 fix, verified 2x on the 2026-07-01
        # capture): this handler was the ONE box bus entry point that ignored motor_control's
        # bus_owned gate AND ran before the box's 0xA0 assign. The UI fires it at boot; on the
        # 2026-07-01 cold boot it held the bus_lock 2.0 s + 5.0 s INSIDE the motor enumerate
        # window and addressed 0x01 44 s BEFORE the assign (X's read parked 2.09 s, Y att1->att2
        # split 5.4 s). STOCK received the SAME boot webhooks and emitted ZERO 0x01 frames
        # pre-assign (fullsweep 47154/47322/47663 vs first box frame 48591) -- its phasing is
        # enforced, not luck. So: no path below may touch the bus while the motor window is open
        # OR before this box is enrolled/connected. A boot-time request simply defers to
        # _connect_init, which owns the preload after the assign (the docstring's intent).
        if action is not None and str(action).strip().upper() == "RUN":
            if a not in self._connected:
                gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x ACTION=RUN -> box not connected/"
                                  "enrolled yet; deferred to connect-init (no bus traffic)" % a)
                return
            if self._motor_bus_busy():
                gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x ACTION=RUN -> motor enumerate owns "
                                  "the bus; retry shortly (no bus traffic)" % a)
                return
            slot_mask = self._slot_mask_from_gcmd(gcmd, default=0x0F)
            ok = self.action.set_pre_loading(a, slot_mask, 0x02, timeout=300.0)
            gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x ACTION=RUN slot=0x%02x -> per-slot re-arm "
                              "0x0d [%02x 02] %s" % (a, slot_mask, slot_mask,
                                                     "ACKed" if ok else "NOT ACKed/no-resp"))
            return
        # ACTION=OPEN / none = the boot single-owner pre-load self-check. Guarded so the touchscreen's
        # 4x boot calls + _connect_init collapse to ONE clean, un-interleaved run.
        if self._preload_done.get(a):
            gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x (ACTION=%s POWER_ON=%s) -> already "
                              "pre-loaded by connect (no-op)" % (a, action, power_on))
            return
        if self._preload_inflight.get(a):
            gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x (ACTION=%s POWER_ON=%s) -> pre-load in "
                              "flight (no-op)" % (a, action, power_on))
            return
        # H4 GATE (2026-07-03): a boot-time UI call lands here (nothing pre-loaded yet). If the
        # box is not yet enrolled/connected, _connect_init WILL run the preload right after the
        # 0xA0 assign -- exactly stock's order (assign at 16:01:04.557, SET_PRE_LOADING 0x0d at
        # 16:01:07.8 inside connect-init). Emitting frames now would address an unassigned 0x01
        # inside the motor window (the 2026-07-01 failure). Defer with zero bus traffic.
        if a not in self._connected:
            # Recovery path preserved: if the boot probe already exhausted its retries (a box
            # that woke late), re-arm ONE more deferred-probe round instead of emitting preload
            # frames here. _deferred_probe defers on the motor window itself, runs the proper
            # connect-init (assign-ordered) and its preload, and is idempotent for connected boxes.
            # Re-arm ONLY when the probe chain is TERMINAL (retries exhausted): while the boot
            # chain is still alive (attempts < max) it will connect the box on its own and its
            # self-re-registrations must stay the single continuation -- a second timer would
            # run overlapping 12 s get_box_state holds. The latch bounds the terminal case to
            # one pending re-arm even if the touchscreen fires this gcode repeatedly;
            # _deferred_probe clears the latch at entry.
            if (self._probe_attempts >= self.PROBE_RETRY_MAX
                    and not self._ui_probe_rearm_pending):
                self._ui_probe_rearm_pending = True
                self._probe_attempts = self.PROBE_RETRY_MAX - 1
                self.reactor.register_callback(self._deferred_probe,
                                               self.reactor.monotonic() + self.PROBE_RETRY_DELAY)
                note = "re-armed the connect probe"
            else:
                note = "connect probe still active/pending"
            gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x (ACTION=%s POWER_ON=%s) -> box not "
                              "connected/enrolled yet; connect-init owns the pre-load after the "
                              "address assign (%s, no direct bus traffic)"
                              % (a, action, power_on, note))
            return
        if self._motor_bus_busy():
            gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x (ACTION=%s POWER_ON=%s) -> motor "
                              "enumerate owns the bus; deferred (no bus traffic)" % (a, action, power_on))
            return
        # Connect did not own it (e.g. box answered after the probe gave up): run the ONE full
        # stock sequence now. Guarded inside _run_preload_sequence against concurrent re-entry.
        hw = self._run_preload_sequence(a)
        done = self._preload_done.get(a)
        gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x (ACTION=%s POWER_ON=%s) -> ran full pre-load "
                          "sequence, %s (hw=%s)"
                          % (a, action, power_on, "done" if done else "INCOMPLETE",
                             ("0x%02x" % hw) if hw is not None else "no-resp"))

    def cmd_BOX_EXTRUDE_PROCESS(self, gcmd):
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        n = self.action.extrude_load_ramp(a, ch)
        gcmd.respond_info("BOX_EXTRUDE_PROCESS 0x%02x ch=0x%02x -> %d/%d ramp stages"
                          % (a, ch, n, len(EXTRUDE_LOAD_RAMP)))

    def cmd_BOX_RETRUDE_PROCESS(self, gcmd):
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        n = self.action.retrude_steps(a, ch)
        gcmd.respond_info("BOX_RETRUDE_PROCESS 0x%02x ch=0x%02x -> %d/%d retract steps"
                          % (a, ch, n, len(RETRUDE_STEPS)))

    # ================= tool-change CHOREOGRAPHY primitives =================
    # Named order from box.cfg BOX_LOAD_MATERIAL_WITH_MATERIAL:
    #   M104 -> BOX_CHECK_MATERIAL -> BOX_CUT_MATERIAL -> BOX_SAVE_FAN
    #   -> BOX_RETRUDE_MATERIAL_WITH_TNN -> BOX_EXTRUDE_MATERIAL -> BOX_EXTRUDER_EXTRUDE
    #   -> BOX_MATERIAL_CHANGE_FLUSH -> BOX_LOAD_MATERIAL_WITH_MATERIAL_END
    # These run as GCODE handlers (macro context allows pause), so blocking RS485 + run_script
    # is legal here (NOT in _handle_ready).

    # Overall wait-through-busy budget (seconds). A real box->nozzle feed (Tn_extrude ~140mm at
    # 360 mm/min ~= 23s, plus the box-side load ramp) can hold the box busy for tens of seconds;
    # during that window the box withholds status replies (operator-observed: red status lights
    # CYCLE throughout the feed and the box does not answer 0x08/0x0a polls until the feed
    # COMPLETES, then answers again). The budget must cover the whole feed. Generous so a slow
    # feed never trips it; the box answering "ready/loaded" returns immediately well inside it.
    WAIT_READY_TIMEOUT_S = 90.0
    WAIT_READY_DWELL_S = 0.3

    def _wait_ready(self, addr, channel=0x00, tries=None, dwell=None, max_silent=None,
                    feeding=True, timeout_s=None):
        """Poll the box until it reports ready, tolerating SUSTAINED SILENCE during an active
        feed as BUSY/in-progress (NOT 'absent/dead'). Returns True if the box reported a
        non-busy (ready/loaded/settled) read within the timeout, False only if the WHOLE
        timeout elapsed with no usable ready signal.

        BUG-2 FIX (2026-06-20, wire-evidenced): the prior version bailed after 3 consecutive
        None reads as "box absent/dead". That was WRONG for the load path. The operator's live
        observation is decisive: during the 0x10 EXTRUDE / 0x11 RETRUDE feed the CFS box's red
        status lights CYCLE the whole time and the box does NOT answer 0x08 GET_HARDWARE_STATUS
        or 0x0a GET_BOX_STATE polls -- it is BUSY executing the feed, not gone. It answers again
        the instant the feed finishes. The old bail abandoned a feed that was actually happening
        (BOX_RETRUDE / BOX_EXTRUDE_MATERIAL each gave up after 3 silent reads). So we now:
          - During a feed (`feeding=True`, the default for the load choreography), silence is
            BUSY: we keep polling for the full `timeout_s` budget and NEVER bail-as-dead on
            silence alone. The loop ends only when the box answers ready/loaded, or the overall
            timeout elapses (a sane upper bound so a truly wedged bus does not hang forever).
          - We probe BOTH signals each iteration: 0x08 GET_HARDWARE_STATUS (ready flag) AND, as
            the stock in-flight liveness/progress signal, 0x0a GET_BOX_STATE (loaded 0x1a20 /
            settled). EITHER a non-busy 0x08 flag OR a LOADED 0x0a state ends the wait as ready.
          - `feeding=False` is the pre-flight entry check (is the box reachable at all before we
            start). There a long all-silent window does mean a likely-absent box, so we still
            time out -- but on the SAME overall-timeout basis, never the old 3-strikes bail.

        Wire basis (hi_rs485_toolchange_capture_2026-06-19.json): on the passive tap the stock
        host fires the EXTRUDE ramp 0000/0400/0500x3/0600/0703 back-to-back after a SINGLE 0x08
        ready check (idx 908->931), and uses 0x0a as the in-flight progress poll (it answers
        1c260002 throughout). It never gates each ramp stage on a fresh ready handshake."""
        if dwell is None:
            dwell = self.WAIT_READY_DWELL_S
        if timeout_s is None:
            timeout_s = self.WAIT_READY_TIMEOUT_S
        # Back-compat: if a caller passed the old `tries` count, honour it as a time budget
        # (tries * dwell) so existing call sites keep a bounded wait.
        if tries is not None:
            timeout_s = min(timeout_s, max(1, tries) * dwell)
        deadline = self.reactor.monotonic() + timeout_s
        any_response = False
        while self.reactor.monotonic() < deadline:
            # PRIMARY ready signal is the 0x0a box-state word, consulted EVERY iteration. LOADED
            # (d3=0x02) is ready in any context; a SETTLED idle frame-status 0x00 is ready for the
            # pre-flight entry check (feeding=False). FIX 2026-06-22 (hw-confirmed): the box's IDLE
            # 0x08 value is 0x01, which the old 0x08-first logic read as perpetual-busy, and the
            # 0x0a state was only consulted when 0x08 was SILENT -- so the BOX_CHANGE_TOOL pre-flight
            # aborted on a perfectly healthy idle box (0x0a status 0x00, responding) because 0x08
            # answered 0x01 every cycle and the settled 0x0a was never checked.
            st = self.action.get_box_state(addr)
            if st is not None:
                any_response = True
                # refresh the slot cache if this poll caught a status-0x30 insert push (non-fatal).
                self._check_insert_event(addr, st)
                if st.get("loaded") or (not feeding and st.get("event") == 0x00):
                    return True
                # status 0x16/d3=0x04 (active/cal) or 'feeding' = box working: keep waiting.
            flag = self.action.get_hardware_status(addr, channel)
            if flag is not None:
                any_response = True
                # 0x01 = the box's idle/global hw value (NOT a hard busy); 0x07 ready, 0x00 clear.
                # A non-0x01 responding flag is also a ready signal (the 0x0a check above is primary).
                if flag != 0x01:
                    return True
            # Both silent (or busy): BUSY-tolerant -- during a feed this is the red-lights-cycling
            # window, do NOT bail; just poll to the deadline.
            self.gcode.run_script_from_command("G4 P%d" % int(dwell * 1000))
        # Timed out. Log truthfully whether we ever heard from the box in this window.
        logging.info("box(open): _wait_ready timed out after %.0fs on addr 0x%02x "
                     "(feeding=%s, any_response=%s) -- %s", timeout_s, addr, feeding,
                     any_response,
                     "feed likely still in progress / box slow" if any_response
                     else "box silent the whole window (possibly absent)")
        return False

    def cmd_BOX_CUT_MATERIAL(self, gcmd):
        """BOX_CUT_MATERIAL: the cut is MECHANICAL (no box func). Ram the toolhead into the
        cutter microswitch on the CUT AXIS, then confirm via 0x05 cut_state.

        SAFETY (hard guard): if switch_pin (the cutter endstop !nozzle_mcu:PB1) is NOT
        configured, we do NOT blind-ram the toolhead -- we abort with a command_error. A blind ram
        with no endstop could crash the toolhead into the frame.

        CUT AXIS (audit fix #11, 2026-06-22): the F018 box.cfg cut geometry is on the X AXIS
        (pre_cut_pos_x: 240, cut_pos_x: 283.5 [commented], check_cut_pos_x_max: 280) -- the old code
        rammed cut_pos_y, which on that cfg equals pre_cut_pos_y (130) and so was a NO-OP cut. We now
        ram the X axis when cut_pos_x is configured (the real cut axis), bounded by
        check_cut_pos_x_max, and fall back to the Y ram only if cut_pos_x is absent (other cfgs).

        *** HARDWARE-PENDING + ENDSTOP-BINDING GAP: a TRUE endstop-bound cut (motion that aborts the
        instant switch_pin trips) needs either a [manual_stepper] cutter with STOP_ON_ENDSTOP=1 or a
        toolhead homing-move primitive bound to switch_pin -- NEITHER of which box.py can synthesize
        from a plain G-code move (a G0 cannot abort on an arbitrary switch_pin). So this remains a
        BOUNDED G0 ram to the configured cut position relying on the mechanical cutter + the operator
        watching. The cut axis (X vs Y) and the endstop binding MUST be confirmed on the rig before
        trusting the ram. WATCH THIS in the supervised test. Escalated to cre-bench-operator. ***"""
        a = self._addr(gcmd)
        switch_pin = self.params.get("switch_pin")
        if not switch_pin:
            raise gcmd.error(
                "BOX_CUT_MATERIAL aborted: no [box] switch_pin configured (cutter endstop). "
                "Refusing to blind-ram the toolhead. Configure switch_pin (e.g. !nozzle_mcu:PB1).")
        pre_x = self._pf("pre_cut_pos_x")
        pre_y = self._pf("pre_cut_pos_y")
        cut_x = self._cut_pos_x()   # calibrated cutter X (save_variables-first, then [box]); may be None
        cut_y = self._pf("cut_pos_y")
        cut_v = self._pf("cut_velocity")
        x_max = self._pf("check_cut_pos_x_max")
        if None in (pre_x, pre_y, cut_v) or (cut_x is None and cut_y is None):
            raise gcmd.error(
                "BOX_CUT_MATERIAL aborted: missing [box] cut geometry "
                "(need pre_cut_pos_x/pre_cut_pos_y/cut_velocity and cut_pos_x or cut_pos_y).")
        # SAFETY bound: refuse if the requested pre/cut X is beyond the configured max travel.
        if x_max is not None and pre_x > x_max:
            raise gcmd.error("BOX_CUT_MATERIAL aborted: pre_cut_pos_x %.2f > check_cut_pos_x_max %.2f"
                             % (pre_x, x_max))
        if x_max is not None and cut_x is not None and cut_x > x_max:
            raise gcmd.error("BOX_CUT_MATERIAL aborted: cut_pos_x %.2f > check_cut_pos_x_max %.2f"
                             % (cut_x, x_max))
        # BOX-1 (2026-06-29 logic review): refuse a ZERO-TRAVEL cut. The cut axis on the F018 is X
        # (the cutter sits at X-MAX). When cut_pos_x is uncalibrated (commented out in box.cfg AND no
        # cut_pos_x save_variable -> cut_x is None) the code below falls to the Y-axis ram; but on the
        # Hi cut_pos_y == pre_cut_pos_y == 130, so that "ram" moves NOWHERE and the filament is never
        # severed -- the choreography then loads new filament against an unsevered strand (jam). Abort
        # with a clear message instead of a silent no-op cut. (A real Y cut is only meaningful on a
        # config that actually travels in Y, which this Hi does not; the wipe likely cleared the
        # cut_pos_x save_variable, so this state is live until the cutter cal is re-run.)
        if cut_x is not None:
            if abs(cut_x - pre_x) < 0.05:
                raise gcmd.error(
                    "BOX_CUT_MATERIAL aborted: cut_pos_x (%.2f) equals pre_cut_pos_x -> the X cut ram "
                    "would not move. Re-run the cutter calibration (MOTOR_CHECK_CUT_POS / CUT_POS_DETECT "
                    "persists cut_pos_x)." % (cut_x,))
        elif cut_y is None or abs(cut_y - pre_y) < 0.05:
            raise gcmd.error(
                "BOX_CUT_MATERIAL aborted: no calibrated cut_pos_x and cut_pos_y == pre_cut_pos_y -> the "
                "cut ram would not move, leaving the filament uncut. Run the cutter calibration "
                "(persists cut_pos_x) before cutting on this config.")
        # high (2026-06-25 re-review): WAIT for hotend temp before the cut ram. Stock puts the
        # dominant ~54s M109->Tn_extrude_temp(220) heat gate INSIDE the cut, before severing
        # (stock-cfs-load-decode.md:87-104). The chain's earlier M104 S200 only SETS a target
        # (200 != 220) and does not block -> the port would otherwise sever cold/under-temp filament.
        cut_temp = self._pf("Tn_extrude_temp")
        if cut_temp is None:
            cut_temp = 220.0
        if cut_temp < 170.0:
            raise gcmd.error("BOX_CUT_MATERIAL aborted: Tn_extrude_temp %.0f below the 170C melt "
                             "floor (refusing to sever cold filament)." % (cut_temp,))
        self.gcode.run_script_from_command("M109 S%d" % int(cut_temp))
        # Position over the cutter, then ram into it. The microswitch (switch_pin) mechanically stops
        # the cut. Prefer the X-axis ram (the F018 cut axis); fall back to Y only if cut_pos_x absent.
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (pre_x, pre_y, cut_v))
        if cut_x is not None:
            gcmd.respond_info("BOX_CUT_MATERIAL: X-axis ram (%.2f,%.2f)->x=%.2f at F%.0f, switch=%s "
                              "[HARDWARE-PENDING -- watch the cut; endstop-binding unverified]"
                              % (pre_x, pre_y, cut_x, cut_v, switch_pin))
            # The ram into the cutter on X. NOTE: a true homing move into switch_pin would be a
            # manual_stepper/endstop move; this G0 relies on the mechanical cutter + the MCU
            # microswitch. Bounded to cut_x (<= check_cut_pos_x_max) -- not an open-ended move.
            self.gcode.run_script_from_command("G0 X%.3f F%.0f" % (cut_x, cut_v))
            # Retract back to the pre-cut X after the cut.
            self.gcode.run_script_from_command("G0 X%.3f F%.0f" % (pre_x, cut_v))
        else:
            gcmd.respond_info("BOX_CUT_MATERIAL: Y-axis ram (%.2f,%.2f)->y=%.2f at F%.0f, switch=%s "
                              "(no cut_pos_x -> Y fallback) [HARDWARE-PENDING -- watch the cut]"
                              % (pre_x, pre_y, cut_y, cut_v, switch_pin))
            self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (cut_y, cut_v))
            self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (pre_y, cut_v))
        # Confirm the cut via 0x05. 0x00 = cut OK; 0x02 = nothing to cut (empty slot -- expected when
        # the panel rams a cut on an already-empty slot, NOT a failure); None/other = unconfirmed.
        # (2026-06-22: 0x02 decoded from stock-vs-empty capture comparison -- see cut_state_code.)
        code = self.action.cut_state_code(a)
        if code is None:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut_state 0x05 NO RESPONSE -- cut UNCONFIRMED "
                              "(CANDIDATE func, silent CFS). Operator: verify the cut visually.")
        elif code == 0x00:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut confirmed (0x05 -> 0x00)")
        elif code == 0x02:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut_state 0x05 -> 0x02 (NOTHING TO CUT -- slot empty; "
                              "expected if the panel rammed a cut on an already-empty slot, not a failure).")
        else:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut_state 0x05 -> 0x%02x NOT-OK -- cut may have FAILED. "
                              "Operator: inspect before continuing." % code)

    # ---- CUTTER X AUTO-CALIBRATION (open port of stock CUT_POS_DETECT @0x9aa90) ----
    # The cutter sits at X-MAX; a hall switch (box switch_pin = !nozzle_mcu:PB1) trips when the blade
    # magnet engages. This finds that X and persists it as [box] cut_pos_x, which BOX_CUT_MATERIAL
    # then rams to on every tool change. MECHANISM: mirror stock's buttons + fine-creep
    # (cut_hall_move @0x153c20), NOT an MCU homing move -- the nozzle_mcu's endstop/trsync support is
    # unverified and a step-then-stop-then-check creep bounds overshoot to one step (a dead sensor
    # just creeps to the cap and aborts instead of ramming the blade at speed). The hall is read via a
    # [gcode_button cutter_endstop] on the same pin (PB1 is otherwise only a dangling switch_pin
    # string Klipper cannot query). Guards per the 2026-06-24 adversarial safety review
    # (cutcal/safety.md): polarity session gate, already-triggered pre-check, homed-X re-validate,
    # strict captured-X clamp, refuse-to-save on a non-move, ALL motion before SAVE_CONFIG.
    def _cutter_button(self):
        return self.printer.lookup_object("gcode_button cutter_endstop", None)

    def _cut_pos_x(self):
        """The calibrated cutter X. Prefer the save_variables value (written by CUT_POS_DETECT via
        SAVE_VARIABLE -- a runtime write with NO restart), because a SAVE_CONFIG restart trips this
        Hi's key298 'Can not update MCU rpi config as it is shutdown' latch (the rpi/linux MCU does
        not survive a soft restart, only a cold power cycle). Fall back to the [box] cut_pos_x value."""
        try:
            sv = self.printer.lookup_object("save_variables", None)
            if sv is not None:
                v = sv.get_status(self.reactor.monotonic()).get("variables", {}).get("cut_pos_x")
                if v is not None:
                    return float(v)
        except Exception:
            pass
        return self._pf("cut_pos_x")

    def _cutter_pressed(self):
        """True if the cutter hall reads engaged (gcode_button state PRESSED, after the pin's !
        invert), False if clear, None if the button object is not configured."""
        btn = self._cutter_button()
        if btn is None:
            return None
        return btn.get_status(self.reactor.monotonic()).get("state") == "PRESSED"

    def _cutter_state(self):
        """Raw cutter-hall state string 'PRESSED'/'RELEASED', or None if [gcode_button
        cutter_endstop] is absent. The Hi cutter is NOT a level endstop: the blade's magnet sits BY
        the hall at rest and the cut pushes the blade AWAY, so the cut shows up as the reading
        CHANGING, not as a fixed 'PRESSED' (operator hardware note 2026-06-24). CUT_POS_DETECT trips
        on a change from the rest reading, so it works whatever the polarity / `!` invert."""
        btn = self._cutter_button()
        if btn is None:
            return None
        return btn.get_status(self.reactor.monotonic()).get("state")

    def cmd_CUTTER_POLARITY_CHECK(self, gcmd):
        """Report the cutter hall state and ARM the cal gate for this session (CUT_POS_DETECT refuses
        until this has run). This Hi cutter is a CHANGE-detector, not a level endstop: the blade
        magnet sits by the hall at rest and the cut pushes it away, so the reading FLIPS at the cut.
        CUT_POS_DETECT auto-detects that flip, so either polarity works; this check just confirms the
        hall is readable and lets the operator watch it toggle (move the blade by hand, re-run, the
        state should change)."""
        st = self._cutter_state()
        if st is None:
            raise gcmd.error(
                "CUTTER_POLARITY_CHECK: no [gcode_button cutter_endstop] in box.cfg/printer.cfg. Add:\n"
                "  [gcode_button cutter_endstop]\n  pin: nozzle_mcu:PB1\n"
                "then cold-cycle and re-run this.")
        self._cutter_polarity_ok = True
        gcmd.respond_info(
            "CUTTER_POLARITY_CHECK: cutter hall reads %s now. Move the blade by hand and re-run -- it "
            "should FLIP to the other state; that flip is what CUT_POS_DETECT looks for (it auto-"
            "detects the change from the rest reading, so either polarity is fine). Gate ARMED." % st)

    def cmd_CUT_POS_DETECT(self, gcmd):
        """Validate the cutter full-press position and persist it to cut_pos_x, the stock
        CUT_POS_DETECT @0x9aa90 way: RAM the toolhead to a full-press TARGET X (fast, not a creep),
        confirm the hall reading CHANGED at that press (a real cut fired), then save the TARGET,
        re-home X, and return to pre-cut. CYCLES>1 repeats the press to double-check a marginal hall.
        The hall is the yes/no "did it cut", NOT the position source. SUPERVISED, hand on the E-stop.
        Params: TARGET= the full-press X (default: the existing cut_pos_x, else check_cut_pos_x_max),
        SPEED= mm/s (default [box] cut_search_speed or 100, capped 120), CYCLES= confirm presses
        (default 1, stock single ram), MAX_X= hard ceiling (default check_cut_pos_x_max). Persists via
        SAVE_VARIABLE (no restart) instead of stock's CXSAVE_CONFIG, because a soft restart trips this
        Hi's key298 rpi-MCU latch -- a KNOWN open-stack issue to investigate (not present on stock)."""
        if self._cutter_button() is None:
            raise gcmd.error("CUT_POS_DETECT: no [gcode_button cutter_endstop] (pin nozzle_mcu:PB1) "
                             "in box.cfg/printer.cfg. Add it and cold-cycle.")
        toolhead = self.printer.lookup_object("toolhead")
        pre_x = self._pf("pre_cut_pos_x")
        cap = self._pf("check_cut_pos_x_max")
        if pre_x is None or cap is None:
            raise gcmd.error("CUT_POS_DETECT: need [box] pre_cut_pos_x and check_cut_pos_x_max.")
        cap = gcmd.get_float("MAX_X", cap, minval=pre_x, maxval=cap)
        # Default the full-press TARGET to the existing cut_pos_x (validate/re-save it), else the cap.
        known = self._cut_pos_x()
        default_target = cap
        if known is not None and pre_x < known <= cap:
            default_target = known
        target = gcmd.get_float("TARGET", default_target, minval=pre_x + 1.0, maxval=cap)
        speed = min(gcmd.get_float("SPEED", self._pf("cut_search_speed", 100.0), above=0.), 120.0)
        cycles = gcmd.get_int("CYCLES", 1, minval=1, maxval=10)
        retract = abs(self._pf("cut_detect_retract", 5.0))
        fr = max(1, int(speed * 60))

        # homed-X guard + re-validate after any auto-home (a failed G28 must not let us probe blind)
        if 'x' not in toolhead.get_status(self.reactor.monotonic())['homed_axes']:
            self.gcode.run_script_from_command("G28 X")
        if 'x' not in toolhead.get_status(self.reactor.monotonic())['homed_axes']:
            raise gcmd.error("CUT_POS_DETECT: X failed to home; no valid X frame, aborting.")

        # go to pre-cut, full stop, sample the REST reading (the reference the cut must change from)
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("G1 X%.3f F3000" % pre_x)
        self.gcode.run_script_from_command("M400")
        rest_state = self._cutter_state()
        if rest_state is None:
            raise gcmd.error("CUT_POS_DETECT: cutter hall not readable; aborting.")

        gcmd.respond_info("CUT_POS_DETECT: rest=%s at X%.2f; pressing to X%.2f at %.0f mm/s, %d "
                          "cycle(s), confirming the hall flips at each full press..."
                          % (rest_state, pre_x, target, speed, cycles))

        # Press FULLY to the target, confirm the hall changed (a real cut), retract clear; repeat
        # CYCLES times (default 1, stock single ram). The target IS the saved cut_pos_x -- the hall
        # only confirms the cut fired, it is not the position source (stock CUT_POS_DETECT). The stock
        # re-home + return run at the end, after the save.
        cut_ok = 0
        for i in range(cycles):
            self.gcode.run_script_from_command("G90")
            self.gcode.run_script_from_command("G1 X%.3f F%d" % (target, fr))
            self.gcode.run_script_from_command("M400")
            # robust read: the marginal hall can read stale/flickery right after the move, so settle
            # and re-sample a few times; the cut shows as ANY read differing from the rest reading
            # (mirrors stock's latched cut_present rather than a single instantaneous sample).
            seen = self._cutter_state()
            for _ in range(5):
                if seen != rest_state:
                    break
                self.reactor.pause(self.reactor.monotonic() + 0.05)
                seen = self._cutter_state()
            changed = (seen != rest_state)
            if changed:
                cut_ok += 1
            gcmd.respond_info("CUT_POS_DETECT: cycle %d/%d pressed to X%.2f -> hall %s (%s)"
                              % (i + 1, cycles, target, seen,
                                 "CUT confirmed" if changed else "NO change -- did not cut"))
            # retract fully clear of the blade so it springs back to rest before the next press
            self.gcode.run_script_from_command("G1 X%.3f F3000" % pre_x)
            self.gcode.run_script_from_command("M400")

        # no cut on any press -> the target does not reach the cutter, or the hall is dead. Save nothing.
        if cut_ok == 0:
            gcmd.respond_info("CUT_POS_DETECT: the hall NEVER changed in %d press(es) to X%.2f -- the "
                              "cutter did not trip. NOTHING saved. (Raise TARGET toward the cutter, or "
                              "check the hall wiring / blade.)" % (cycles, target))
            return
        if cut_ok < cycles:
            gcmd.respond_info("CUT_POS_DETECT: WARNING the hall flipped on only %d of %d presses -- "
                              "inconsistent cut; saving anyway, but inspect the cutter." % (cut_ok, cycles))
        # strict clamp before persist
        if not (pre_x < target <= cap):
            raise gcmd.error("CUT_POS_DETECT: target X=%.2f outside (%.2f, %.2f]; NOT saving."
                             % (target, pre_x, cap))

        # Persist via SAVE_VARIABLE (runtime write to cfs_variables.cfg, NO restart). A SAVE_CONFIG
        # restart trips this Hi's key298 "Can not update MCU rpi config as it is shutdown" latch (the
        # rpi/linux MCU does not survive a soft restart; only a cold power cycle does). _cut_pos_x()
        # reads this save_variable first, so the new value is LIVE immediately -- no restart needed.
        self.gcode.run_script_from_command("SAVE_VARIABLE VARIABLE=cut_pos_x VALUE=%.2f" % target)
        gcmd.respond_info("CUT_POS_DETECT: cut confirmed at X=%.2f on %d/%d presses. Saved "
                          "cut_pos_x=%.2f to save_variables (live now, no restart, no SAVE_CONFIG)."
                          % (target, cut_ok, cycles, target))
        # Stock tail: re-home X and return to pre-cut. G28 X may surface the cosmetic z-align
        # "!! timeout" in the StoneLabs console -- that is the deferred client-side UI timeout, not a
        # fault; klippy completes the home (known open-stack issue, pinned).
        self.gcode.run_script_from_command("G28 X")
        self.gcode.run_script_from_command("G1 X%.3f F3000" % pre_x)
        self.gcode.run_script_from_command("M400")

    # ---- UNLOAD / RETRUDE (stock 2-frame START/FINISH pair) helpers ----
    # REBUILT 2026-06-25 from stock-cfs-retract-decode.md (C3+C4) + the choreography spec. The UNLOAD
    # is the 0x11 RETRUDE sent as a single START/FINISH COMMAND PAIR, BOTH frames carrying the slot
    # bitmask, with ONE interleaved toolhead G1 E-15 F360 between them, and completion gated on the
    # TOOLHEAD filament switch (_toolhead_filament_detected() == False) -- NOT on a 0x11 reply status
    # byte (the old 0x14/0x00/0x16 status-poll model is wire-disproven: both frames ACK with the
    # identical bare f701030011ca and 0x14/0x16 never appear). This replaces the old bounded N-pull
    # status-poll loop (which addressed NO slot in the prime frame and gated on the refuted status).

    def _retrude_prep_once(self, addr, sensor_field):
        """Emit ONE GET_FILAMENT_SENSOR read (stock 08 00 = material before the start frame, 08 01 =
        connections between start and finish). stock-cfs-retract-decode.md:82,88 -- one each, in
        ORDER (material first), NOT a repeated per-pull block. sensor_field 0x00=material, 0x01=
        connections. Idempotent read; tolerant of silence."""
        return self.action.get_hardware_status(addr, sensor_field & 0xFF)

    def _retrude_melt_guard(self, gcmd):
        """MELT-FLOOR guard before any host-side extruder retract (G1 E-). A cold hotend silently
        fails to pull the filament out of the gears -- exactly the reported 'activated for a moment,
        pulled back, then did nothing' symptom. Mirror of the LOAD-path guard
        (cmd_BOX_EXTRUDER_EXTRUDE / cmd_BOX_MATERIAL_CHANGE_FLUSH): pick the configured retrude temp
        (TEMP= override, else [box] Tn_extrude_temp), refuse below MIN_EXTRUDE_TEMP, then M109 to
        ensure the hotend is actually AT/above it before the E- move. The box.cfg unload macro
        (BOX_RETRUDE_MATERIAL_WITH_TNN) calls BOX_SET_TEMP (M104, non-blocking) first; this M109 is
        the blocking wait that makes the heat real before we pull. Returns the effective temp."""
        retr_t = self._pf("Tn_extrude_temp")            # the box's configured melt temp
        retr_t = gcmd.get_float("TEMP", retr_t)
        if retr_t is None:
            # No configured retrude/extrude temp and no TEMP=. Use the melt floor as a safe default
            # rather than firing a cold pull (the cold-pull no-op is the reported failure mode).
            retr_t = float(MIN_EXTRUDE_TEMP)
            gcmd.respond_info("BOX_RETRUDE_MATERIAL: no Tn_extrude_temp/TEMP= -- defaulting the "
                              "melt-floor to %dC for the retract pull." % MIN_EXTRUDE_TEMP)
        if retr_t < MIN_EXTRUDE_TEMP:
            raise gcmd.error(
                "BOX_RETRUDE_MATERIAL aborted: retract temp %.0fC is below the MIN_EXTRUDE_TEMP "
                "floor (%dC). A cold hotend cannot pull the filament out (no-op retract). "
                "Heat the hotend first." % (retr_t, MIN_EXTRUDE_TEMP))
        # Ensure the hotend is actually hot enough BEFORE the E- pull (blocking).
        self.gcode.run_script_from_command("M109 S%d" % int(retr_t))
        return retr_t

    def _retrude_toolhead_pull(self):
        """The SINGLE interleaved toolhead retract between the start and finish frames:
        G1 E-15 F360 (RETRUDE_TOOLHEAD_PULL_MM / _VEL). stock-cfs-retract-decode.md:86,111 -- the .so
        EMITS -15/360 (box.cfg says -20/600, but the .so derives -15/360 internally); LITERAL, NOT
        buffer_empty_len / Tn_retrude_velocity, and exactly ONCE for the whole unload (not per-pull).
        Skips if the hotend is below the melt floor (a cold E- is a no-op that strips the gear); the
        caller melt-guards (M109) first."""
        try:
            ext = self.printer.lookup_object("extruder", None)
            temp = ext.get_status(self.reactor.monotonic()).get("temperature", 0.0) if ext else 0.0
        except Exception:
            temp = 0.0
        if temp < MIN_EXTRUDE_TEMP:
            return
        self.gcode.run_script_from_command("M83")
        self.gcode.run_script_from_command(
            "G1 E-%.3f F%.0f" % (RETRUDE_TOOLHEAD_PULL_MM, RETRUDE_TOOLHEAD_PULL_VEL))

    def _retrude_wait_sensor_clear(self, addr, deadline):
        """Poll the TOOLHEAD filament switch for not-detected (the stock completion gate), bounded by
        `deadline`. stock-cfs-retract-decode.md:92-94: completion is `filament_sensor false` (the
        switch goes not-detected right at the slow finish ACK, ~9.6s in the capture), corroborated by
        GET_BOX_STATE 3rd byte 0x00->0x01. Returns True when the switch reports not-detected, False if
        the budget expires first. If no toolhead sensor is configured (returns None), we cannot gate
        on it -- fall back to the GET_BOX_STATE corroboration (loaded flag cleared) or, failing that,
        treat the completed finish frame as success (return True) so a sensorless rig still unloads."""
        had_sensor = self._toolhead_filament_detected() is not None
        while self.reactor.monotonic() < deadline:
            det = self._toolhead_filament_detected()
            if det is False:
                return True
            # Corroboration: GET_BOX_STATE 3rd byte 0x00->0x01 = slot emptied (loaded flag cleared).
            st = self.action.get_box_state(addr)
            if st is not None and not st.get("loaded", False) and not st.get("feeding", True):
                # Box reports the slot no longer loaded/feeding. If we have a toolhead sensor, prefer
                # it (keep polling until it clears); if we do NOT, this is our completion signal.
                if not had_sensor:
                    return True
            self.gcode.run_script_from_command("G4 P%d" % int(RETRUDE_SENSOR_POLL_DT_S * 1000))
        # Budget expired. If there was never a sensor to gate on, do not fail a sensorless rig.
        if not had_sensor:
            return True
        return False

    def _retrude_pull_loop(self, gcmd, addr, channel):
        """The stock 2-FRAME START/FINISH RETRUDE sequence (the UNLOAD completion gate).
        REBUILT 2026-06-25 (stock-cfs-retract-decode.md C3+C4; replaces the old bounded N-pull
        status-poll loop). Sequence, all on the box controller addr:
            SET_BOX_MODE  04 0001                      (once; enter_feed_mode)
            GET_FILAMENT_SENSOR 08 00 (material)       (once, before START)
            START  0105ff[slot]00                      (slot bitmask in byte4 -- C3 fix)
            G1 E-15 F360                               (ONE interleaved toolhead pull -- C4/E-15 fix)
            GET_FILAMENT_SENSOR 08 01 (connections)    (once, between START and FINISH)
            FINISH 0105ff[slot]01                      (slot bitmask in byte4; SLOW ACK ~9.6s)
        Completion is gated on _toolhead_filament_detected() == False (the toolhead filament switch),
        corroborated by GET_BOX_STATE 3rd byte 0x00->0x01 -- NOT on a 0x11 reply status byte (the
        0x14/0x00/0x16 model is wire-disproven: both frames ACK with the identical bare f701030011ca).

        The wall-clock deadline is set BEFORE the START frame and EVERY blocking call (both frames +
        the sensor wait) is clamped to the remaining budget, so the worst-case gcode-mutex hold is
        bounded by RETRUDE_WALL_BUDGET_S (~60s) even on a jam. On the sensor failing to clear within
        the budget we raise a RECOVERABLE gcmd.error (releases the gcode mutex so the touchscreen
        RETRY re-runs the unload -- mirrors the stock key849 'failed to exit connections' retry).
        Box is left in FEED mode (no print-restore, no 0x0f release, no 0x05 cut) -- caller owns any
        follow-on. The 0x11 reply status, when present, is logged as a DEFENSIVE diagnostic only."""
        try:
            ch_index = channel_to_tool(channel)
        except ValueError:
            ch_index = None
        deadline = self.reactor.monotonic() + RETRUDE_WALL_BUDGET_S
        # Mark the retract context so a concurrent 0x0a poll that latches to status 0x16 / d3=0x04 is
        # NOT mis-attributed to the insert-cal wedge by _note_cal_stall. Cleared in the finally below.
        self._in_retract = True
        try:
            # SET_BOX_MODE 04 0001 once (enter_feed_mode), then GET_FILAMENT_SENSOR 08 00 (material)
            # once before the START frame -- stock order, material first (C4; not a per-pull block).
            self.action.enter_feed_mode(addr)                       # 04 0001
            self._retrude_prep_once(addr, 0x00)                     # 08 00 (material)
            # START frame: 0105ff[slot]00 -- the SLOT BITMASK in byte4 (C3 fix; the old mask-0x00
            # prime addressed no slot). Clamped to the remaining budget.
            remaining = deadline - self.reactor.monotonic()
            if remaining > 0:
                st_start = self.action.retrude_status(
                    addr, channel, RETRUDE_START_PHASE,
                    timeout=min(RETRUDE_PULL_TIMEOUT_S, remaining))
                self._retrude_log_status(gcmd, "START", st_start, ch_index)
            # ONE interleaved toolhead pull G1 E-15 F360 (C4; literal, once, between the frames).
            self._retrude_toolhead_pull()
            # GET_FILAMENT_SENSOR 08 01 (connections) once, between START and FINISH (stock order).
            self._retrude_prep_once(addr, 0x01)                     # 08 01 (connections)
            # FINISH frame: 0105ff[slot]01 -- slot bitmask in byte4; the box HOLDS this ACK ~9.6s
            # while it reels the filament fully in, so use the longer finish timeout (still clamped
            # to the remaining wall budget).
            remaining = deadline - self.reactor.monotonic()
            if remaining > 0:
                st_finish = self.action.retrude_status(
                    addr, channel, RETRUDE_FINISH_PHASE,
                    timeout=min(RETRUDE_FINISH_TIMEOUT_S, remaining))
                self._retrude_log_status(gcmd, "FINISH", st_finish, ch_index)
            # COMPLETION GATE: the toolhead filament switch must go not-detected (corroborated by
            # GET_BOX_STATE 3rd byte 0x00->0x01). Bounded by the remaining wall budget but at least a
            # short floor so a finish that just ACKed gets a moment to settle.
            sensor_deadline = min(deadline,
                                  self.reactor.monotonic() + RETRUDE_SENSOR_WAIT_S)
            if self._retrude_wait_sensor_clear(addr, sensor_deadline):
                gcmd.respond_info(
                    "BOX_RETRUDE_MATERIAL: retract COMPLETE on T%s (toolhead filament switch cleared "
                    "/ box slot emptied)." % (ch_index if ch_index is not None else "?"))
                return True
            # The sensor never cleared within the budget = a genuine jam. Raise a RECOVERABLE error so
            # the gcode mutex releases and the panel RETRY (re-invoke the unload) works. Mirrors stock
            # key849 "failed to exit connections".
            raise gcmd.error(
                "retrude error, failed to exit connections (T%s) -- the toolhead filament switch did "
                "not clear within %.0fs. Clear any jam and RETRY the unload (the touchscreen RETRY "
                "re-runs it)."
                % (ch_index if ch_index is not None else "?", RETRUDE_WALL_BUDGET_S))
        finally:
            self._in_retract = False

    def _retrude_log_status(self, gcmd, which, st, ch_index):
        """DEFENSIVE diagnostic only (C4): the 0x11 reply status does NOT gate completion (the stock
        wire shows both frames ACK with the identical bare f701030011ca / status 0x00, and the
        0x14/0x16 payloads never appear). We log a non-0x00 / unexpected status if one ever shows up,
        but it does not change control flow -- the toolhead filament switch is the gate."""
        if st is None:
            logging.info("box(open): RETRUDE %s frame on T%s -- no/slow reply (gating on the toolhead "
                         "switch, not the 0x11 status).", which,
                         ch_index if ch_index is not None else "?")
            return
        if st == RETRUDE_DONE:
            return
        # A 0x14 / 0x16 / other: capture-unconfirmed on the 2026-06-25 wire; note it for the operator.
        note = {RETRUDE_INPROGRESS: "0x14 (capture-unconfirmed 'in-progress')",
                RETRUDE_EMPTY_NAK: "0x16 (capture-unconfirmed 'empty-slot NAK')"}.get(
                    st, "0x%02x (unexpected)" % st)
        gcmd.respond_info("BOX_RETRUDE_MATERIAL: %s frame returned status %s -- logged as a "
                          "diagnostic; completion still gates on the toolhead filament switch."
                          % (which, note))

    def cmd_BOX_RETRUDE_MATERIAL(self, gcmd):
        """BOX_RETRUDE_MATERIAL: the UNLOAD retract -- the stock 2-FRAME 0x11 START/FINISH PAIR on the
        box bus, PLUS the single interleaved toolhead G1 E-15 F360 pull.

        RETRUDE REBUILD 2026-06-25 (stock-cfs-retract-decode.md C3+C4 -- replaces the bounded N-pull
        status-poll loop). The old path: (1) the START/PRIME frame addressed NO slot (mask 0x00) where
        stock carries the slot bitmask in byte4 of BOTH frames (C3); (2) gated completion on the 0x11
        reply status (0x00 done / 0x14 re-pull / 0x16 empty), which is wire-disproven -- both frames
        ACK with the IDENTICAL bare f701030011ca and the 0x14/0x16 payloads never appear (C4); (3)
        fired the toolhead pull per-iteration at E-30/F600 instead of the .so's single E-15/F360.
        Now (stock-faithful): melt-floor guard (M109) -> SET_BOX_MODE 04 0001 -> GET_FILAMENT_SENSOR
        08 00 (material) -> START 0105ff[slot]00 -> ONE G1 E-15 F360 -> GET_FILAMENT_SENSOR 08 01
        (connections) -> FINISH 0105ff[slot]01, completion gated on the TOOLHEAD filament switch going
        not-detected (corroborated by GET_BOX_STATE 3rd byte 0x00->0x01), with a generous finish-ACK
        timeout (~13s for the slow ~9.6s reel-in) and a wall-clock budget -> RECOVERABLE gcmd.error on
        a genuine jam (panel-retry compatible). The 0x11 reply status is logged as a DEFENSIVE
        diagnostic only. The box is left in FEED mode (no print-restore / 0x0f release / 0x05 cut)."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        gcmd.respond_info("BOX_RETRUDE_MATERIAL ch=0x%02x: stock 2-frame 0x11 START/FINISH pair "
                          "(slot in byte4) with ONE interleaved toolhead E-%.0f F%.0f; completion "
                          "gates on the toolhead filament switch [HARDWARE-PENDING -- verify unload]"
                          % (ch, RETRUDE_TOOLHEAD_PULL_MM, RETRUDE_TOOLHEAD_PULL_VEL))
        # MELT FLOOR FIRST: ensure the hotend is hot enough to pull (M109) before the E- move. A cold
        # pull is a silent no-op. The box.cfg unload macro's BOX_SET_TEMP only M104'd (async).
        self._retrude_melt_guard(gcmd)
        # Stock 2-frame START/FINISH sequence + the single interleaved toolhead pull; completion gated
        # on the toolhead filament switch (raises a recoverable error on a real jam).
        self._retrude_pull_loop(gcmd, a, ch)

    def _toolhead_filament_detected(self):
        """Host toolhead filament-switch state: True / False, or None if no such sensor exists.
        [box] filament_sensor: names the Klipper [filament_switch_sensor] (default 'filament_sensor',
        wired to nozzle_mcu:PB15). This is the authoritative 'filament reached the extruder' signal
        that stock gates the buffer-fill feed on; the RS-485 0x10 reply does NOT carry it
        (decode-confirmed, 2026-06-23). Never raises -- a missing/odd sensor returns None."""
        name = self._pf("filament_sensor", "filament_sensor", cast=str)
        obj = self.printer.lookup_object("filament_switch_sensor " + name, None)
        if obj is None:
            return None
        try:
            return bool(obj.get_status(self.reactor.monotonic()).get("filament_detected"))
        except Exception:
            return None

    def cmd_BOX_EXTRUDE_MATERIAL(self, gcmd):
        """BOX_EXTRUDE_MATERIAL: enter feed mode -> engage feeder -> one-shot ready ping -> SENSOR-
        GATED load ramp (loop the 0500 push, gate 0600/0703 on the toolhead switch, re-run the cycle
        until the switch latches; feed-to-gears fix 2026-06-30) -> cut_state -> per-channel print
        mode -> release. The hotend purge is NOT here; it is the later BOX_MATERIAL_CHANGE_FLUSH.

        Wire (capture idx 908-936): 08 00 (ready) -> 0f 01 (engage) -> 08 00 (ready) ->
        10 [slot]0000 + ramp -> 05 CUT_STATE -> 04 [slot]00 (print mode) -> 0f 00 (release).
        BUG-2 FIX (2026-06-20): the per-op handler (a) ran the wait with the old bail-as-dead
        logic so it abandoned the ramp after 3 silent reads from the busy box, finishing at
        '1/5 ramp', and (b) was missing the 0x0f engage/release that bracket the feed on the
        wire (only _change_tool did them). Now: engage the feeder, wait THROUGH busy, run the
        full ramp to completion (all 5 stages SENT), then release -- reconciled with the proven
        _change_tool STEP 4/5/9 sequence. The ramp is no longer gated per-stage on a ready poll
        (stock fires it back-to-back).

        DECODE CONFIRM (2026-06-20, cfs.load-feed-choreography.protocol-decode.md Addendum 2,
        change (B)): the stock LOAD is STRICTLY SEQUENTIAL -- during BOX_EXTRUDE_MATERIAL the
        klippy window shows print_time FROZEN with NOT a single extruder/toolhead move; the hotend
        G1 E purge fires only LATER in BOX_MATERIAL_CHANGE_FLUSH after the feeder is released. The
        'all three extruders push together' the operator feels is the BOX-INTERNAL fan-out (slot
        extruder + 4-way) from the single 0x10 [slot] ramp; the HOTEND is a separate, later step.
        So this handler is CORRECT as-is and must stay sequential: do NOT add any concurrent hotend
        G1 E overlap here (an earlier recommendation; the fresh capture overturns it). The decoded
        order engage 0x0f 01 -> 5-stage 0x10 ramp 0000/0400/0500x3/0600/0703 -> 0x05 cut-chk ->
        0x04 [slot]00 print-mode -> 0x0f 00 release matches the wire exactly."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        gcmd.respond_info("BOX_EXTRUDE_MATERIAL ch=0x%02x: feed-mode + engage + load ramp + print mode" % ch)
        # LOAD BLOCKER L1 FIX (2026-06-23, STOCK_CHOREOGRAPHY_AND_FIXES_2026-06-23.md, stock LOAD idx0):
        # the stock load's FIRST action frame is 0x04 [0x00, channel] = enter feed mode for the SELECTED
        # slot, BEFORE the 0x0f engage. box.py was missing it, so the box was never placed into feed mode
        # and the 0x0f engage did not drive the rollers -- a fresh load never fed (the "rollers don't
        # activate" symptom). Emit it first, with the resolved slot channel. (End-of-feed L3 / second
        # 0x08 selector L4 are correct-for-slot-A and capture-gated for B/C/D; left unchanged.)
        self.action.enter_feed_mode(a, ch)
        # Engage the feeder motor before the load (wire 0x0f 01).
        self.action.ctrl_motor(a, True)
        # STOCK-FIDELITY (2026-06-22, cfs_stock_load_timing decode): the stock ready gate is a SINGLE
        # one-shot 0x08 ping (fire-and-log -- stock proceeds on ANY reply: it got 0x00 then 0x01 and
        # fired the ramp anyway). It is NOT a busy-poll. Removed the fabricated _wait_ready 90s loop
        # (the reported ~94s stall): a busy box stays silent on 0x08/0x0a during the feed, so that
        # loop always ran its full WAIT_READY_TIMEOUT_S budget. The REAL ready mechanism is the
        # per-0x10-stage blocking reply (extrude() timeout=EXTRUDE_STAGE_TIMEOUT_S below), which the
        # ramp already does. Net: ~94s artificial wait -> ~21s real box feed, behavior unchanged.
        flag = self.action.get_hardware_status(a, 0x00)   # one-shot liveness ping; do NOT gate on it
        logging.info("box(open): BOX_EXTRUDE_MATERIAL 0x%02x ready-ping 0x08 -> %s (one-shot, "
                     "proceeding regardless -- stock behavior)", a,
                     ("0x%02x" % flag) if flag is not None else "no-resp")
        # SENSOR-GATED feed to the gears (feed-to-gears-decode/FEED_TO_GEARS_FIX_DESIGN.md,
        # 2026-06-30). The stock 0x10 ramp is NOT the fixed list [0,4,5,5,5,6,7]: it LOOPS the 0500
        # push and gates 0600/0703 on the toolhead filament switch (box:extrude_process_stage7),
        # RE-RUNNING the whole cycle until the switch latches True (STOCK_feed_to_gears.md Q1/Q2/Q4).
        # The earlier "GAP-1 TOP-UP REMOVED / stop-at-the-buffer is by-design" premise was WRONG: in
        # this build BOX_EXTRUDER_EXTRUDE is bookkeeping-only and the hotend purge lives in
        # CHANGE_FLUSH, so nothing else pushes filament from the buffer to the gears -- the single
        # fire-once ramp left it halfway past the buffer and CHANGE_FLUSH then dry-fired. Mirror
        # _retrude_pull_loop: wall-clock deadline up front, every blocking extrude() clamped to the
        # remaining budget, completion gated on the switch, a RECOVERABLE gcmd.error on the bound
        # (releases the gcode mutex so the touchscreen RETRY re-runs the load).
        wall_budget = self._pf("load_topup_wall_budget", LOAD_TOPUP_WALL_BUDGET_S)
        max_pushes = self._pf("load_topup_max_bursts", LOAD_TOPUP_MAX_BURSTS, cast=int)
        have_sensor = self._toolhead_filament_detected() is not None
        deadline = self.reactor.monotonic() + wall_budget
        deadline_fn = lambda: deadline - self.reactor.monotonic()
        latched = False
        cycles = 0
        while deadline_fn() > 0:
            cycles += 1
            latched = self.action.extrude_load_ramp_gated(
                a, ch, self._toolhead_filament_detected, deadline_fn, max_pushes)
            if not have_sensor:
                # No toolhead switch on this rig (sensor None): cannot gate -- run ONE cycle and stop
                # (degrades to the old fire-once behavior ONLY when no sensor exists).
                break
            if latched:
                break
        if have_sensor and not latched:
            # The switch never tripped within the budget = filament never reached the gears (empty
            # slot / jam). Recoverable error: releases the gcode mutex so the panel RETRY re-runs.
            raise gcmd.error(
                "BOX_EXTRUDE_MATERIAL: filament did not reach the extruder -- the toolhead filament "
                "switch never tripped within %.0fs over %d ramp cycle(s) on ch 0x%02x. Clear any jam "
                "/ check the slot is loaded, then RETRY the load." % (wall_budget, cycles, ch))
        cs = self.action.cut_state(a)
        if cs is False:
            gcmd.respond_info("BOX_EXTRUDE_MATERIAL: cut_state 0x05 NOT-OK after load -- inspect.")
        # Enter per-channel print mode (wire: 04 [channel] 00).
        self.action.set_print_mode(a, ch)
        # Release the feeder motor (wire 0x0f 00) now the load is done.
        self.action.ctrl_motor(a, False)
        if have_sensor:
            gcmd.respond_info("BOX_EXTRUDE_MATERIAL ch=0x%02x -> filament reached the extruder "
                              "(toolhead switch tripped) after %d ramp cycle(s); print-mode set, "
                              "feeder released" % (ch, cycles))
        else:
            gcmd.respond_info("BOX_EXTRUDE_MATERIAL ch=0x%02x -> ran %d ramp cycle (no toolhead "
                              "sensor to gate on); print-mode set, feeder released" % (ch, cycles))

    def cmd_BOX_EXTRUDER_EXTRUDE(self, gcmd):
        """BOX_EXTRUDER_EXTRUDE: the extruder feed motion that pushes the new filament to the
        nozzle (Tn_extrude, Tn_extrude_velocity), AFTER ensuring Tn_extrude_temp is reached.

        SAFETY (hardening 2026-06-08):
         - MELT FLOOR (MAJOR-2): the effective temp (TEMP= override or Tn_extrude_temp) must be
           >= MIN_EXTRUDE_TEMP. Below that we raise gcmd.error -- no cold extrude (strips/clogs).
         - FEED BOUND (MAJOR-2b a): the feed length is clamped to MAX_EXTRUDE_FEED (or [box]
           Tn_extrude_max) so a bad config can't push a huge length into the path.
         - LOAD GATE (MAJOR-2b b): only do the long blind feed if the slot is actually loaded
           (get_box_state reports loaded). If the CFS is silent / did not confirm the load, we
           SHORTEN the blind feed to a probe length and warn -- not blind-grind 140 mm into a
           possibly-empty path. Missing-CFS tolerance is kept (no crash).

        DECODE NOTE (2026-06-20, cfs.load-feed-choreography.protocol-decode.md Addendum 2, change
        (C)): the load gate now reads get_box_state()['loaded'] == (state data[3]==0x02), which is
        the wire-correct print-mode flag (1:1 with the SET_MODE 0x04 [slot]00 command). The OLD
        '0x1a20 loaded / 0x1a1f feeding' two-byte state-word model was wrong: b0/b1 are an opaque
        firmware base that drifts per box (0x1a20 -> 0x1b26/0x1c24 -> 0x1d21), not a load flag --
        gating on b0==0x1a was the dry-purge cause. That fix already lives in get_box_state; this
        handler only consumes its 'loaded' key. (Stock note: on the stock host this macro is
        bookkeeping-only -- the hotend G1 E lives in BOX_MATERIAL_CHANGE_FLUSH. The open port does
        the hotend feed here instead; that is functionally OK as long as exactly ONE of
        EXTRUDER_EXTRUDE / CHANGE_FLUSH issues the hotend G1 E, to avoid double-feeding.)"""
        ch = self._channel_from_gcmd(gcmd)
        a = self._addr(gcmd)
        ext = self._pf("Tn_extrude")            # e.g. 140 mm
        ext_v = self._pf("Tn_extrude_velocity")  # e.g. 360 mm/min
        ext_t = self._pf("Tn_extrude_temp")      # e.g. 220 C
        # TEMP= override (still subject to the melt floor below; do NOT trust above=0.).
        ext_t = gcmd.get_float("TEMP", ext_t)
        if ext_t is None:
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: no Tn_extrude_temp in [box] and no TEMP= -- "
                              "refusing to extrude cold (would jam/strip). Configure Tn_extrude_temp.")
            return
        # MELT FLOOR: hard cold-extrude guard. A caller passing TEMP=5 would otherwise M109 S5
        # then G1 E -- a cold grind. Raise rather than feed.
        if ext_t < MIN_EXTRUDE_TEMP:
            raise gcmd.error(
                "BOX_EXTRUDER_EXTRUDE aborted: effective extrude temp %.0fC is below the "
                "MIN_EXTRUDE_TEMP floor (%dC). Refusing to cold-extrude (strips gears / clogs)."
                % (ext_t, MIN_EXTRUDE_TEMP))
        if ext is None or ext_v is None:
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: no Tn_extrude/_velocity in [box] -- nothing to feed.")
            return
        # FEED BOUND: clamp the blind feed to a sane ceiling.
        max_feed = self._pf("Tn_extrude_max", MAX_EXTRUDE_FEED)
        if ext > max_feed:
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: Tn_extrude %.1f > max %.1f -- clamping."
                              % (ext, max_feed))
            ext = max_feed
        # STOCK-FIDELITY (2026-06-22, cfs_stock_load_timing decode): NO wait needed here. The
        # preceding BOX_EXTRUDE_MATERIAL ramp already BLOCKED to completion on its per-0x10-stage
        # replies, so by the time this bookkeeping-only handler runs the slot is already loaded.
        # Removed the fabricated _wait_ready 90s loop (the reported ~92s stall) -- a busy box stays
        # silent on 0x08/0x0a so it always burned its full budget. Just read get_box_state ONCE for
        # the load gate (data[3]==0x02) and report; the load already happened.
        # LOAD GATE: was the slot actually loaded by the preceding box load? get_box_state
        # 'loaded' (state data[3]==0x02, the wire-correct print-mode flag) confirms it. A None read
        # = silent CFS (no crash, but we don't trust a blind 140 mm into a possibly-empty path).
        st = self.action.get_box_state(a)
        loaded = bool(st and st.get("loaded"))
        # DECODE FIX (2026-06-20, Addendum 2, mustFix 1): stock EXTRUDER_EXTRUDE is BOOKKEEPING-ONLY
        # -- it does NO hotend G1 E. The single hotend purge is owned by BOX_MATERIAL_CHANGE_FLUSH
        # (the captured G1 E158.75). The box.cfg LOAD macro calls EXTRUDER_EXTRUDE THEN CHANGE_FLUSH
        # in sequence, so a G1 E here too double-fed ~140+60mm at the hotend vs the stock's single
        # ~158.75mm (over-extrude / jam). This handler now only VERIFIES the box-side load reached
        # print-mode (data[3]==0x02) and reports; the hotend feed+purge happens once, in CHANGE_FLUSH.
        if not loaded:
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: slot NOT confirmed loaded (state=%s) -- the "
                              "box-side feed did not reach print-mode; CHANGE_FLUSH will still purge "
                              "but the path may be empty. Operator: verify filament reached the "
                              "toolhead sensor. [HARDWARE-PENDING]" % (st["raw"] if st else "no-resp"))
            logging.warning("box(open): BOX_EXTRUDER_EXTRUDE on UNCONFIRMED slot "
                            "(addr 0x%02x ch 0x%02x, state=%s)", a, ch, st["raw"] if st else "no-resp")
        else:
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: box-side load confirmed (print-mode "
                              "data[3]==0x02); bookkeeping only -- hotend purge runs in CHANGE_FLUSH.")
        # NO hotend G1 E here (decode: stock EXTRUDER_EXTRUDE is no-motion). The temp wait + the
        # single hotend purge are done by CHANGE_FLUSH (its M109 + G1 E). Do not feed the hotend here.

    def _flush_cap(self):
        """The PER-CYCLE purge cap = [box] box_need_clean_length_max (80 on F018), else 80.
        REPURPOSED 2026-06-22 (audit): box_need_clean_length_max is the per-CYCLE cap that drives the
        flush breakdown, NOT a ceiling on the total purge (the old reading). The Hi box.cfg has no
        such key, so the default 80 (= the F018 value the wire breakdowns verify) is used there."""
        cap = self._pf("box_need_clean_length_max", FLUSH_CYCLE_CAP_DEFAULT)
        if cap is None or cap <= 0:
            cap = FLUSH_CYCLE_CAP_DEFAULT
        cap = float(cap)
        # SAFETY (review blocker, 2026-06-22): clamp the per-cycle cap so a mis-set
        # box_need_clean_length_max cannot make a single oversized G1 E purge. The verified cap is
        # 80; FLUSH_CAP_MAX (160) bounds it without clamping any real flush.
        if cap > FLUSH_CAP_MAX:
            cap = FLUSH_CAP_MAX
        return cap

    def _flush_cycles(self, total, cap=None):
        """Split a TOTAL flush purge length into per-cycle purges, capped at `cap`.
        FLUSH LOOP SPEC (2026-06-22, cfs.primitive-audit-and-flush.md, verified 2/2 + 1):
            if total <= cap:  [total]
            else:             [cap] + [(total-cap)/n]*n   with n = ceil((total-cap)/cap)
        i.e. cycle 1 = the full cap, the remainder split EQUALLY across the remaining cycles.
        Verified: 158.75->[80,78.75], 343.33->[80,65.83x4], 101.25->[80,21.25]. Returns the list of
        per-cycle purge lengths; this list's LENGTH is both the purge count and the wipe count."""
        if cap is None:
            cap = self._flush_cap()
        cap = float(cap)
        total = float(total)
        if total <= 0:
            return []
        if total <= cap:
            return [total]
        import math
        rest = total - cap
        n = int(math.ceil(rest / cap))
        if n < 1:
            n = 1
        # SAFETY (review blocker, 2026-06-22): bound the cycle count so a pathological total/cap can
        # never produce an unbounded purge+wipe loop. The largest verified real run is 5 remainder
        # cycles (total 343.33); n is the REMAINDER cycle count (total cycles = n + 1, the leading
        # cap cycle), so cap it at FLUSH_CYCLES_MAX - 1. If exceeded we clamp here (defensive); the
        # handler ALSO clamps the total up-front so this branch is unreachable for a sane config.
        if n > FLUSH_CYCLES_MAX - 1:
            n = FLUSH_CYCLES_MAX - 1
        per = rest / n
        return [cap] + [per] * n

    def _default_flush_len(self):
        """Default change-flush TOTAL feed length = the BOX-MOTOR wheel-advance TARGET.
        FLUSH LENGTH (box_wrapper.flush-feed.decode.md, 2026-06-25 -- BINARY-CONFIRMED):
            flush_len = nozzle_volume/2.4 + (flush_volume/2.4) * flush_multiplier
                      = FLUSH_TOTAL_BASE + FLUSH_VOL_COEFF * flush_volume * flush_multiplier
        material_volume_to_length(v) = v/2.4 (vdiv const @0x148de8; 1/2.4 == 5/12 EXACTLY -> the
        port's 5/12 coefficient is binary-confirmed). The wire pins nozzle_volume/2.4 == 76.25 ->
        nozzle_volume == 183 on the Hi (NOT the CFS-C 108); flush_multiplier default == 1. So the
        port's 76.25 + (5/12)*flush_volume is numerically correct, and FLUSH_TOTAL_BASE is read from
        [box] nozzle_volume when present (nozzle_volume/2.4) else the 76.25 wire default.

        This is now the BOX-MOTOR wheel-advance target (|mm| the wheel must advance), NOT a hotend
        purge length -- the flush feed is driven by the box motor over reg-0x0e, not a G1 E purge
        (decode THE ANSWER). The macro normally passes the TOTAL via LEN=; when neither LEN= nor a
        [box] flush_volume is available, fall back to [box] box_flush_default_len, else
        FLUSH_TOTAL_DEFAULT. Returns the TOTAL feed length."""
        # Base = nozzle_volume/2.4 (read [box] nozzle_volume if set, else the 76.25 wire default).
        nv = self._pf("nozzle_volume", NOZZLE_VOLUME_DEFAULT)
        base = (nv / 2.4) if (nv is not None and nv > 0) else FLUSH_TOTAL_BASE
        mult = self._pf("flush_multiplier", FLUSH_MULTIPLIER_DEFAULT)
        if mult is None or mult <= 0:
            mult = FLUSH_MULTIPLIER_DEFAULT
        # flush_volume formula (the wire-verified total). [box] flush_volume is normally supplied by
        # the slicer-driven macro; if present here, use the formula.
        vol = self._pf("flush_volume")
        if vol is not None and vol > 0:
            return base + FLUSH_VOL_COEFF * vol * mult
        # A1 (2026-06-30 stock capture): with NO flush_volume in the gcode, stock falls back to the
        # [box] Tn_extrude config default (140 mm on the Hi) -- NOT 158.75, NOT a separate flush
        # default. Allow a [box] box_flush_default_len override if explicitly set, else Tn_extrude=140.
        cfg = self._pf("box_flush_default_len")
        if cfg is not None and cfg > 0:
            return cfg
        return self._pf("Tn_extrude", 140.0)

    def cmd_BOX_MATERIAL_CHANGE_FLUSH(self, gcmd):
        """BOX_MATERIAL_CHANGE_FLUSH / FLUSH: the change flush -- move to the purge position, heat,
        then purge the computed flush_len THROUGH THE HOTEND (G1 E) in cap-sized cycles (each gated by
        the measuring wheel as an under-feed/clog watchdog, with a nozzle wipe per cycle), then a small
        toolhead retract. The macro passes LEN / VELOCITY / TEMP.

        *** A1 FIX 2026-06-30 (stock-capture-20260630 decode, cfs-feed-to-nozzle.decode.md -- SUPERSEDES
        the box-motor-flush theory in the rest of this docstring). THE BULK FLUSH IS A HOTEND G1 E PURGE,
        NOT a box-motor reg-0x0e loop. On the wire the stock flush leaves the box bus READ-ONLY (0x0e
        wheel + 0x0a state reads, ZERO 0x10/0x0f feed frames) while print_time advances ~23 s -- that is
        the HOTEND extruder pushing filament through the nozzle. The 2026-06-25 _flush_box_motor_feed
        rebuild was the DRY-PURGE regression: after EXTRUDE_MATERIAL releases the feeder and
        EXTRUDER_EXTRUDE no-ops, nothing fed the hotend, so the nozzle never got wet and filament sat at
        the gears (the operator's "reaches the extruder but not the hotend, flush runs dry"). The 0x0e
        wheel is a PASSIVE watchdog (it turns because the hotend pulls filament through it). The
        box-motor description below is RETAINED FOR HISTORY ONLY. ***

        REBUILT 2026-06-25 (box_wrapper.flush-feed.decode.md -- DEFINITIVE, supersedes the prior
        N-cycle hotend G1 E purge). THE ANSWER from the box_wrapper.so disasm (material_flush
        @0x13dea8): the bulk flush feed is the BOX MOTOR, NOT the toolhead extruder. The
        `0x1 0x4 0xff 0xe 0x1` MEASURING_WHEEL GET frame BOTH triggers the box feed motor to advance
        filament AND reads back the IEEE-754 wheel position; material_flush LOOPS re-polling the
        wheel and comparing the advance (|mm_now - mm_start|) against the computed flush_len until
        reached (the ~146 mm advance seen on the wire). The stock firmware does NOT issue a G1 E / G0 E
        purge of the flush length through the hotend (grep G1 E/G0 E over the flush window = 0 hits).
        A port that purged the full flush length with the hotend over-extrudes relative to stock (the
        box is ALSO feeding) -> blob / over-pressure risk.

        flush_len = nozzle_volume/2.4 + (flush_volume/2.4)*flush_multiplier = the port's wire-correct
        76.25 + (5/12)*flush_volume (1/2.4 == 5/12 binary-confirmed; nozzle_volume==183 on the Hi, NOT
        the CFS-C 108). Computed by _default_flush_len(); LEN= overrides it as the wheel-advance TARGET.

        TOOLHEAD E moves kept (decode line 28-30): (1) the optional, GATED ~buffer_empty_len gear-
        engage bite -- check_and_extrude @0x07bc84, fired only when the buffer_empty_len gate is TRUE
        (skipped on a fresh insert where the gate is false -> zero G1 E, matching the capture); (2) the
        1.5 mm post-flush retract G91 / G1 E-1.5 F600 / G90 (last_flush slot 0x141038). BOX_GO_TO_
        EXTRUDE_POS (purge position) and BOX_NOZZLE_CLEAN (the X-endstop wipe) remain the surrounding
        choreography, called via _run_box_command so [box] geometry / has_extrude_pos are honoured.

        HARDWARE-PENDING (2026-06-25): the prior toolhead-G1E flush HW-works per memory; this is a
        FIDELITY rebuild to the wire-confirmed box-motor mechanism. Verify on a live load/color-change
        (wheel advances ~flush_len, no hotend over-purge). The buffer_empty_len gate condition (decode
        @0x13e6bc) is approximated here by the box-reported wheel/feed condition; the EXACT gate
        predicate is a cre-cython-mapper escalation (see ESCALATION below)."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        # LEN= is the BOX-MOTOR wheel-advance TARGET (mm the wheel must advance); _default_flush_len
        # computes nozzle_volume/2.4 + (5/12)*flush_volume*flush_multiplier (== 76.25 + (5/12)*vol on
        # the Hi) or the configurable fallback when no LEN= is given.
        # SAFETY: maxval bounds the TARGET so a bad LEN= (slicer typo, runaway flush matrix) cannot
        # drive an unbounded box feed. FLUSH_TOTAL_MAX (600) is ~1.75x the largest verified real total
        # (343.33) -- a real flush is never clamped, but a LEN=10000 raises a clean gcmd.error.
        total = gcmd.get_float("LEN", self._default_flush_len(),
                               above=0., maxval=FLUSH_TOTAL_MAX)
        velocity = gcmd.get_float("VELOCITY", self._pf("Tn_extrude_velocity", 360.0), above=0.)
        temp = gcmd.get_float("TEMP", self._pf("Tn_extrude_temp", 220.0), above=0.)
        # MELT FLOOR: the box motor pushes COLD filament through the HOT nozzle, so the nozzle must be
        # at temp before the feed (the pwm-under-load the operator saw is the box pushing through the
        # melt zone). Refuse below the cold-extrude floor.
        if temp < MIN_EXTRUDE_TEMP:
            raise gcmd.error(
                "BOX_MATERIAL_CHANGE_FLUSH aborted: flush temp %.0fC below MIN_EXTRUDE_TEMP "
                "(%dC). Refusing -- the box feeds cold filament through the nozzle." % (temp, MIN_EXTRUDE_TEMP))
        # SAFETY: get_float's maxval only validates an EXPLICIT LEN=; a default from _default_flush_len
        # (mis-set [box] box_flush_default_len / huge flush_volume) bypasses it. Re-check here.
        if total > FLUSH_TOTAL_MAX:
            raise gcmd.error(
                "BOX_MATERIAL_CHANGE_FLUSH aborted: computed flush target %.1f mm exceeds "
                "FLUSH_TOTAL_MAX (%.0f mm). Refusing an unbounded feed -- check LEN= / "
                "[box] flush_volume / box_flush_default_len." % (total, FLUSH_TOTAL_MAX))
        if total <= 0:
            gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH: computed target %.1f -> nothing to flush." % total)
            return
        gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH ch=0x%02x flush_len=%.2f v=%.0f temp=%.0f "
                          "(go-to-pos -> M109 -> HOTEND G1 E purge in <=%.0fmm cycles + per-cycle nozzle "
                          "wipe + wheel under-feed watchdog -> 1.5mm retract) "
                          "[A1 2026-06-30 stock-capture fix: hotend purge, NOT box-motor]"
                          % (ch, total, velocity, temp, self._flush_cap()))
        # STAGE 1 (once): move the toolhead to the purge/flush position (stock BOX_GO_TO_EXTRUDE_POS,
        # M1500). Reuses the existing handler so [box] extrude_pos_x/y, has_extrude_pos and the
        # detour-Y are honoured; it no-ops cleanly if has_extrude_pos != 1.
        self._run_box_command("BOX_GO_TO_EXTRUDE_POS", gcmd)
        # STAGE 2 (once): reach temp before any feed (the box pushes through the hot nozzle).
        self.gcode.run_script_from_command("M109 S%d" % int(temp))
        # STAGE 3 (A1 FIX 2026-06-30): purge the flush_len THROUGH THE HOTEND in cap-sized G1 E cycles
        # (stock-faithful per cfs-feed-to-nozzle.decode.md). M83 = relative E so the purge does not
        # disturb absolute extruder state. _flush_cycles splits total at _flush_cap (box_need_clean_
        # length_max = 80): e.g. 101.25 -> [80, 21.25] (the 2 flush/clean cycles the operator saw on
        # stock), 140 -> [80, 60]. Per cycle: read the wheel before, G1 E the cycle through the hotend,
        # M400 wait, read the wheel after as an UNDER-FEED/CLOG watchdog (the wheel turns because the
        # hotend pulls filament through it -- it is NOT the feed actuator), then the X-endstop nozzle
        # wipe. The wheel reads are the same passive 0x0e GETs stock issues during its flush.
        self.gcode.run_script_from_command("M83")
        cap = self._flush_cap()
        for cyc in self._flush_cycles(total, cap):
            mm0 = self.action.measuring_wheel_mm(a)
            self.gcode.run_script_from_command("G1 E%.3f F%.0f" % (cyc, velocity))
            self.gcode.run_script_from_command("M400")
            mm1 = self.action.measuring_wheel_mm(a)
            if (mm0 is not None and mm1 is not None
                    and abs(mm1 - mm0) < cyc * FLUSH_WHEEL_MIN_FRAC):
                raise gcmd.error(
                    "BOX_MATERIAL_CHANGE_FLUSH: under-feed/clog -- the hotend extruded %.1f mm but the "
                    "measuring wheel advanced only %.1f mm. Clear the filament path and RETRY."
                    % (cyc, abs(mm1 - mm0)))
            # per-cycle X-endstop nozzle wipe (stock BOX_NOZZLE_CLEAN == POP_FILAMENT_OUT, one per
            # cycle -- honours [box] extrude_pos_x / has_extrude_pos via the existing handler).
            self._run_box_command("BOX_NOZZLE_CLEAN", gcmd)
        # STAGE 4: the 1.5 mm post-flush toolhead retract (stock last_flush, slot 0x141038). Relative E
        # so it does not disturb absolute extruder state.
        self.gcode.run_script_from_command("G91")
        self.gcode.run_script_from_command(
            "G1 E-%.3f F%.0f" % (FLUSH_POST_RETRACT_LEN_MM, FLUSH_POST_RETRACT_VEL))
        self.gcode.run_script_from_command("G90")

    def _flush_box_motor_feed(self, gcmd, addr, flush_len):
        """Drive the BOX MOTOR over reg-0x0e to advance the measuring wheel by `flush_len` mm.
        box_wrapper.flush-feed.decode.md (2026-06-25): the `0x1 0x4 0xff 0xe 0x1` MEASURING_WHEEL GET
        frame BOTH triggers the box feed motor AND reads the wheel float; the stock material_flush
        loop re-polls the wheel and compares the advance against the target until reached. The wheel
        is monotonic (climbs in magnitude as filament feeds), so we track |mm_now - mm_start|.

        Watchdogs: (a) a no-advance STALL watchdog -- if |advance| does not grow by
        FLUSH_WHEEL_STALL_EPS_MM for FLUSH_WHEEL_STALL_S, the box feed has stalled (clog / empty path)
        -> recoverable gcmd.error (stock key845 'nozzle is blocked' / macro_flush_err); (b) a hard
        FLUSH_WHEEL_WALL_BUDGET_S wall-clock ceiling so the gcode mutex hold is bounded. Both raise a
        RECOVERABLE gcmd.error so the touchscreen RETRY (re-invoke the flush) works. Returns the
        achieved advance on success."""
        mm0 = self.action.measuring_wheel_mm(addr)
        if mm0 is None:
            raise gcmd.error(
                "BOX_MATERIAL_CHANGE_FLUSH aborted: no measuring-wheel reply from the box "
                "(addr 0x%02x). Cannot drive the box-motor flush feed. Check the CFS connection." % addr)
        wall_deadline = self.reactor.monotonic() + FLUSH_WHEEL_WALL_BUDGET_S
        best_adv = 0.0
        last_progress_t = self.reactor.monotonic()
        polls = 0
        while True:
            now = self.reactor.monotonic()
            if now >= wall_deadline:
                raise gcmd.error(
                    "BOX_MATERIAL_CHANGE_FLUSH aborted: box-motor flush feed did not reach the "
                    "%.1f mm target within %.0fs (advanced %.1f mm). Clear any clog and RETRY the "
                    "flush." % (flush_len, FLUSH_WHEEL_WALL_BUDGET_S, best_adv))
            # Re-send the 0x0e GET (re-triggers the box motor) and read the wheel.
            mm = self.action.measuring_wheel_mm(addr)
            polls += 1
            if mm is not None:
                adv = abs(mm - mm0)
                if adv >= best_adv + FLUSH_WHEEL_STALL_EPS_MM:
                    best_adv = adv
                    last_progress_t = now
                elif adv > best_adv:
                    best_adv = adv
                if best_adv >= flush_len:
                    gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH: box-motor feed reached %.1f mm "
                                      "(target %.1f) in %d wheel polls." % (best_adv, flush_len, polls))
                    return best_adv
            # STALL watchdog: no measurable advance for FLUSH_WHEEL_STALL_S.
            if now - last_progress_t >= FLUSH_WHEEL_STALL_S:
                raise gcmd.error(
                    "BOX_MATERIAL_CHANGE_FLUSH aborted: the nozzle is blocked / box feed stalled "
                    "(measuring wheel advanced only %.1f of %.1f mm, no motion for %.0fs). This is "
                    "the measuring-wheel clog watchdog. Clear the clog and RETRY the flush."
                    % (best_adv, flush_len, FLUSH_WHEEL_STALL_S))
            # Pace the polls (each re-triggers the motor). Use a G4 dwell (the same in-handler pacing
            # _wait_ready uses) rather than reactor.pause -- it stays inside the gcode greenlet and
            # lets the reactor service the 485 fd between polls.
            self.gcode.run_script_from_command("G4 P%d" % int(FLUSH_WHEEL_POLL_DT_S * 1000))

    def cmd_BOX_NOZZLE_CLEAN(self, gcmd):
        """BOX_NOZZLE_CLEAN: the stock nozzle wipe. REBUILT 2026-06-24 from the box_wrapper.so
        decode (nozzle_clean_slow @0x13a158, box_wrapper.toolhead-motion.decode.md) + the live [box]
        geometry. It is a velocity-limited X/Y SWEEP between the scraper posts: X oscillates between
        clean_right_pos_x (-5) and extrude_pos_x (-18.5) at the clean/safe Y (130), bracketed by a
        Y move to safe_pos_y. It is NOT an X-min ram. The prior open port rammed X10 (POSITIVE X,
        AWAY from the X-endstop scraper), so the wipe traveled too far the wrong way, missed the
        scraper, and the purge pooled on the bed (operator report 2026-06-23). The negative-X targets
        are valid here -- BOX_GO_TO_EXTRUDE_POS already drives X to extrude_pos_x=-18.5. Skip cleanly
        if has_extrude_pos != 1 or the geometry keys are absent (no blind move). The exact pass count
        + an accel/slowdown profile are stock-fidelity refinements still to confirm against a stock
        motion capture; the SWEEP GEOMETRY (the operator's issue) is wire/config-confirmed."""
        if self._pf("has_extrude_pos", 0.0) != 1.0:
            gcmd.respond_info("BOX_NOZZLE_CLEAN: has_extrude_pos != 1 -- no clean geometry, skip.")
            return
        right_x = self._pf("clean_right_pos_x")
        left_x = self._pf("extrude_pos_x")            # stock sweeps LEFT to extrude_pos_x
        safe_y = self._pf("safe_pos_y")
        if right_x is None or left_x is None or safe_y is None:
            gcmd.respond_info("BOX_NOZZLE_CLEAN: missing clean_right_pos_x / extrude_pos_x / "
                              "safe_pos_y in [box] -- skip wipe (no blind move).")
            return
        right_y = self._pf("clean_right_pos_y", safe_y)
        left_y = self._pf("clean_left_pos_y", safe_y)
        vel = self._pf("clean_velocity", 12000.0)
        passes = int(self._pf("nozzle_clean_passes", 3))   # stock oscillation count (decode ~3)
        gcmd.respond_info("BOX_NOZZLE_CLEAN: scraper sweep X %.2f <-> %.2f at Y%.2f, %d pass(es), "
                          "F%.0f [HARDWARE-PENDING -- watch it reach the scraper]"
                          % (right_x, left_x, safe_y, passes, vel))
        # Snapshot accel, boost for the brisk sweep (stock SET_VELOCITY_LIMIT ACCEL=5000), restore after.
        th = self.printer.lookup_object("toolhead", None)
        snap_accel = None
        if th is not None:
            try:
                snap_accel = th.get_status(self.reactor.monotonic()).get("max_accel")
            except Exception:
                snap_accel = None
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("SET_VELOCITY_LIMIT ACCEL=5000 ACCEL_TO_DECEL=30000")
        self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (safe_y, vel))             # clear Y to safe
        self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (right_x, right_y, vel))  # right post
        for _ in range(max(1, passes)):
            self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (left_x, left_y, vel))    # sweep LEFT over scraper
            self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (right_x, right_y, vel))  # back RIGHT
        self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (safe_y, vel))             # clear Y
        self.gcode.run_script_from_command("M400")
        if snap_accel:
            self.gcode.run_script_from_command("SET_VELOCITY_LIMIT ACCEL=%.0f ACCEL_TO_DECEL=%.0f"
                                               % (snap_accel, snap_accel))

    def cmd_BOX_MATERIAL_FLUSH(self, gcmd):
        # Alias: same behavior as the change-flush (FLUSH = repeated 0x10 EXTRUDE).
        self.cmd_BOX_MATERIAL_CHANGE_FLUSH(gcmd)

    # ---- temp / fan / positioning primitives ----
    def cmd_BOX_SET_TEMP(self, gcmd):
        """BOX_SET_TEMP: set the hotend target (non-blocking) for the change temp. Uses TEMP=
        or the [box] Tn_extrude_temp. M104 (no wait) -- the choreography waits later via M109."""
        temp = gcmd.get_float("TEMP", self._pf("Tn_extrude_temp", 220.0), above=0.)
        gcmd.respond_info("BOX_SET_TEMP S%d" % int(temp))
        self.gcode.run_script_from_command("M104 S%d" % int(temp))

    def cmd_BOX_SAVE_FAN(self, gcmd):
        """BOX_SAVE_FAN: snapshot the current fan PIN values so BOX_RESTORE_FAN can restore them
        after the flush. Reads fan0/fan2 output_pin/fan objects if present; tolerant if absent."""
        snap = {}
        for fan_name in ("fan", "fan0", "fan2"):
            obj = self.printer.lookup_object("output_pin " + fan_name, None) \
                or self.printer.lookup_object("fan_generic " + fan_name, None) \
                or (self.printer.lookup_object("fan", None) if fan_name == "fan" else None)
            if obj is not None:
                try:
                    st = obj.get_status(self.reactor.monotonic())
                    snap[fan_name] = st.get("value", st.get("speed"))
                except Exception:
                    pass
        self._fan_snapshot = snap
        gcmd.respond_info("BOX_SAVE_FAN: snapshot %s" % (snap if snap else "(no fan objects found)"))

    def cmd_BOX_RESTORE_FAN(self, gcmd):
        """BOX_RESTORE_FAN: restore the fan values BOX_SAVE_FAN snapshotted. No-op if nothing saved."""
        snap = self._fan_snapshot or {}
        for fan_name, val in snap.items():
            if val is None:
                continue
            if fan_name == "fan":
                self.gcode.run_script_from_command("M106 S%d" % int(round(float(val) * 255)))
            else:
                self.gcode.run_script_from_command("SET_PIN PIN=%s VALUE=%.3f" % (fan_name, float(val)))
        gcmd.respond_info("BOX_RESTORE_FAN: restored %s" % (snap if snap else "(nothing saved)"))

    def cmd_BOX_GO_TO_EXTRUDE_POS(self, gcmd):
        """BOX_GO_TO_EXTRUDE_POS: move the toolhead to the change/purge extrude position
        (extrude_pos_x/y), optionally via the detour Y (detour_pos_y) if configured. Only moves
        if has_extrude_pos is set (K1_MAX vs f008 distinction in box.cfg)."""
        if self._pf("has_extrude_pos", 0.0) != 1.0:
            gcmd.respond_info("BOX_GO_TO_EXTRUDE_POS: has_extrude_pos != 1 -- no extrude position, skip.")
            return
        ex = self._pf("extrude_pos_x")
        ey = self._pf("extrude_pos_y")
        if ex is None or ey is None:
            gcmd.respond_info("BOX_GO_TO_EXTRUDE_POS: missing extrude_pos_x/y in [box] -- skip.")
            return
        detour_y = self._pf("detour_pos_y") if str(self.params.get("detour_y", "")).strip().lower().startswith("true") else None
        gcmd.respond_info("BOX_GO_TO_EXTRUDE_POS: -> (%.2f,%.2f)%s [HARDWARE-PENDING]"
                          % (ex, ey, (" via detour y=%.2f" % detour_y) if detour_y is not None else ""))
        self.gcode.run_script_from_command("G90")
        if detour_y is not None:
            self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (detour_y, self._pf("clean_velocity", 12000.0)))
        self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (ex, ey, self._pf("clean_velocity", 12000.0)))

    def cmd_BOX_MOVE_TO_SAFE_POS(self, gcmd):
        """BOX_MOVE_TO_SAFE_POS: move Y to the safe position (safe_pos_y) clear of the cutter."""
        sy = self._pf("safe_pos_y")
        if sy is None:
            gcmd.respond_info("BOX_MOVE_TO_SAFE_POS: no safe_pos_y in [box] -- skip.")
            return
        gcmd.respond_info("BOX_MOVE_TO_SAFE_POS: Y -> %.2f [HARDWARE-PENDING]" % sy)
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (sy, self._pf("clean_velocity", 12000.0)))

    def cmd_BOX_MOVE_TO_CUT(self, gcmd):
        """BOX_MOVE_TO_CUT: position the toolhead at the cut PRE-position (pre_cut_pos_x/
        pre_cut_pos_y) at cut_velocity. This is the host-orchestrated 'move_to_cut' the stock
        .so exposes (grouped with go_to_extrude_pos / cut_* as toolhead motion, not a bus func).
        Stock gcode_macro.cfg (QUIT_MATERIAL, DO_CUT, CANCEL_PRINT) calls it with NO params.

        This handler POSITIONS only -- it does NOT ram the cutter. The mechanical cut (ramming
        into the switch_pin microswitch + 0x05 confirm) belongs to BOX_CUT_MATERIAL; the stock
        macros that call BOX_MOVE_TO_CUT do their own retract/move afterward. Mirrors the
        positioning step of cmd_BOX_CUT_MATERIAL and reuses the same check_cut_pos_x_max bound.
        SAFETY: if the cut pre-position is missing from [box], skip (no blind move)."""
        pre_x = self._pf("pre_cut_pos_x")
        pre_y = self._pf("pre_cut_pos_y")
        if pre_x is None or pre_y is None:
            gcmd.respond_info("BOX_MOVE_TO_CUT: missing pre_cut_pos_x/pre_cut_pos_y in [box] -- skip.")
            return
        cut_v = self._pf("cut_velocity", self._pf("clean_velocity", 12000.0))
        x_max = self._pf("check_cut_pos_x_max")
        # SAFETY bound: refuse if the requested cut X is beyond the configured max travel.
        if x_max is not None and pre_x > x_max:
            raise gcmd.error("BOX_MOVE_TO_CUT aborted: pre_cut_pos_x %.2f > check_cut_pos_x_max %.2f"
                             % (pre_x, x_max))
        gcmd.respond_info("BOX_MOVE_TO_CUT: -> cut pre-pos (%.2f,%.2f) at F%.0f [HARDWARE-PENDING]"
                          % (pre_x, pre_y, cut_v))
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (pre_x, pre_y, cut_v))

    # ================= ERROR / JAM / RETRY =================
    # Jam = get_box_state stays 0x1a1f (feeding, not advancing to 0x1a20 loaded) AND
    # get_buffer_state empty after a feed. On the wire a RETRY = re-issue 0x0f motor-engage +
    # 0x11 RETRUDE feed, then re-poll 0x0a/0x0c. All tolerant of a silent CFS (no crash).

    def _masked_presence(self, material, remain, slot_mask):
        """Filament presence over ONLY the slots selected in slot_mask, honoring the wire
        encodings (2026-07-03, BOX-G2 fix): the 0x03 remain reply is positional with 0xff
        NOT-IN-MASK sentinels (an empty selected slot reads 0x00, a not-selected slot 0xff),
        and the 0x02 material reply is the per-slot ASCII map whose NOT-selected tokens must be
        ignored. The old any(b != 0) test read the 0xff sentinels as filament, so an EMPTY slot
        always looked present. Returns True (filament in a selected slot), False (selected
        slot(s) read empty), or None (no signal for any selected slot: silent CFS stays unknown)."""
        sig = False
        present = False
        if remain is not None:         # parity with _ingest_slot_reads ([] carries no signal either way)
            sel = [i for i in range(4) if slot_mask & (1 << i)]
            rb = {}
            if len(remain) >= 4:
                for i in sel:
                    rb[i] = remain[i]
            else:
                for j, i in enumerate(sel):
                    if j < len(remain):
                        rb[i] = remain[j]
            for b in rb.values():
                if b != 0xFF:
                    sig = True
                    if b != 0x00:
                        present = True
        if not present and material:
            toks = {}
            for tok in material.split(';'):
                if ':' in tok:
                    name, val = tok.split(':', 1)
                    name = name.strip().upper()
                    if name in ('A', 'B', 'C', 'D'):
                        toks[ord(name) - ord('A')] = val.strip()
            for i in range(4):
                if slot_mask & (1 << i) and i in toks:
                    sig = True
                    if toks[i].lower() not in ('none', ''):
                        present = True
        if not sig:
            return None
        return present

    def _is_jammed(self, addr, channel):
        """True if the slot looks jammed: filament PRESENT in the slot, state word still FEEDING
        (0x1a1f, not LOADED 0x1a20), AND the buffer node reads empty. None reads -> 'unknown' ->
        not a hard jam (a silent CFS must not false-trigger a jam).
        FIX 2026-06-22 (hw-confirmed): an EMPTY/idle slot is ALWAYS feeding(not-loaded)+buffer-empty,
        which is NOT a jam -- it has no filament to feed. Without a presence gate, cmd_BOX_CHECK_
        MATERIAL_REFILL false-positived on an empty slot and _retry_feed spuriously RETRUDEd it
        (observed: a slot-1 insert triggered a 3-pull retract of EMPTY slot 2). Require PRESENCE.
        FIX 2026-07-03 (BOX-G2): the presence test itself was sentinel-blind -- any(b != 0) over a
        single-slot 0x03 reply counted the 0xff not-in-mask sentinels as filament, so an EMPTY slot
        still always passed the gate and the spurious-retrude path was live again on any runout
        event. Presence now goes through _masked_presence (mask-aware, 0xff-aware, both reads)."""
        st = self.action.get_box_state(addr)
        buf = self.action.get_buffer_state(self.action.buffer_node_addr(channel))
        feeding = bool(st and st.get("feeding"))
        empty = bool(buf and buf.get("empty"))
        remain = self.action.read_remain(addr, channel)
        material = self.action.read_material(addr, channel)
        present = (self._masked_presence(material, remain, channel) is True)
        return feeding and empty and present

    def cmd_BOX_ERROR_CLEAR(self, gcmd):
        """BOX_ERROR_CLEAR (box.cfg BOX_CHECK_MATERIAL calls this): clear any latched box error
        state. Decoded behavior: ensure the box is in a ready state before a change. We poll
        hardware status and report; tolerant of silence (no crash)."""
        a = self._addr(gcmd)
        flag = self.action.get_hardware_status(a, 0x00)
        gcmd.respond_info("BOX_ERROR_CLEAR 0x%02x: hw=%s (cleared/ready check)"
                          % (a, ("0x%02x" % flag) if flag is not None else "no-resp"))

    def cmd_BOX_ERROR_RESUME_PROCESS(self, gcmd):
        """BOX_ERROR_RESUME_PROCESS: after an operator clears a jam pause, resume the feed.
        Re-engages the feeder motor (0x0f) and re-runs the feed, then re-polls. Delegates the
        feed retry to the TNN retry process."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        gcmd.respond_info("BOX_ERROR_RESUME_PROCESS 0x%02x ch=0x%02x: re-engage + retry feed" % (a, ch))
        self.action.ctrl_motor(a, True)
        self._retry_feed(gcmd, a, ch)

    def cmd_BOX_TNN_RETRY_PROCESS(self, gcmd):
        """BOX_TNN_RETRY_PROCESS: the RETRY-press handler. Re-run engage + feed + re-poll, the
        decoded jam-recovery sequence. Bounded retries; tolerant of a silent CFS."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        gcmd.respond_info("BOX_TNN_RETRY_PROCESS 0x%02x ch=0x%02x: RETRY feed" % (a, ch))
        self.action.ctrl_motor(a, True)
        self._retry_feed(gcmd, a, ch)

    def _retry_feed(self, gcmd, addr, channel, max_retries=3):
        """Re-run the feed (0x0f engage already done by caller) + 0x11 RETRUDE feed on the CFS
        CONTROLLER (addr 0x01), then re-poll 0x0a state / 0x0c buffer. Stops when the slot reads
        LOADED (not feeding) or after max_retries. SAFETY: bounded loop, never infinite; a silent
        CFS just exhausts the bound and reports 'unconfirmed' rather than hanging.

        WIRE-FIDELITY FIX (2026-06-20, confirmed-from-raw): the RETRUDE was sent to the buffer node
        (0x81+) with data=[channel] (1 byte). The raw tool-change captures prove the CFS RETRUDE
        (func 0x11) is addressed to the CONTROLLER 0x01 with data=[slot_bitmask, phase], phase 0x00
        then 0x01 -- identical to the cmd_BOX_RETRUDE_MATERIAL / RETRUDE_STEPS path, which was
        already correct. Evidence (hi_rs485_toolchange_capture_2026-06-19.json): T1 RETRUDE
        f70105ff110200df then f70105ff110201d8, T2 f70105ff110400a1 then f70105ff110401a6, T0
        f70105ff110100e0 then f70105ff110101e7, each ACKed by the box with f701030011ca (status
        0x00, empty data). The func-0x11 traffic on 0x81/0x82 (e.g. f781040011011d, f782040011011d)
        is single-byte X/Y FOC-servo traffic sharing the RS-485 wire (its appearance on 0x82 rules
        out the buffer-node reading) -- NOT a CFS RETRUDE. So we now send the feed-retry RETRUDE to
        the controller addr with the [slot, phase] step bytes from RETRUDE_STEPS. The buffer-node
        addr is still used for the 0x0c GET_BUFFER_STATE re-poll below (that is the real per-channel
        feed-side node). Revert: restore buf_addr routing with data=[channel] + [0x01]/[0x02]."""
        buf_addr = self.action.buffer_node_addr(channel)
        for attempt in range(1, max_retries + 1):
            # C3 (2026-06-25 wire re-review): the feed-retry RETRUDE START/PRIME carries the SLOT
            # BITMASK in byte4, NOT mask 0x00. Stock retrude is a START (0105ff11[slot]00) + FINISH
            # (0105ff11[slot]01) pair -- BOTH frames carry the slot (tool-change capture proves
            # T1=0x02 / T2=0x04 / T0=0x01 in both). The old mask-0x00 PRIME (0105ff110000) addressed
            # no slot on the wire; this is the same bug fixed in _retrude_pull_loop, second site.
            # START = [channel, 0x00]; the PULL below already carries [channel, 0x01].
            self.action.retrude_status(addr, channel, RETRUDE_PRIME_PHASE,
                                       timeout=RETRUDE_PREP_TIMEOUT_S)
            self._wait_ready(addr, 0x00, tries=20)
            self.action.retrude(addr, channel, RETRUDE_STEPS[1])
            st = self.action.get_box_state(addr)
            buf = self.action.get_buffer_state(buf_addr)
            loaded = bool(st and st.get("loaded"))
            not_empty = bool(buf and not buf.get("empty"))
            if loaded or not_empty:
                gcmd.respond_info("_retry_feed: slot loaded on attempt %d (state=%s buffer=%s)"
                                  % (attempt, st["raw"] if st else "?",
                                     "filled" if not_empty else "?"))
                return True
        gcmd.respond_info("_retry_feed: feed UNCONFIRMED after %d attempts (silent CFS or still "
                          "jammed) -- operator: check the filament path." % max_retries)
        return False

    def cmd_BOX_CHECK_MATERIAL_REFILL(self, gcmd):
        """BOX_CHECK_MATERIAL_REFILL (runout_gcode target): the filament-sensor runout check.
        The host-side sensor is the MCU pin (nozzle_mcu:PB15, owned by [filament_switch_sensor]);
        the box-bus side re-polls state/buffer and, if a feed looks needed, kicks a retry feed.
        Tolerant of a silent CFS.

        INSERT-PRESENCE NOTE (2026-06-20, decode change (D)): on a fresh filament INSERT the box
        auto-feeds the new slot to its park AUTONOMOUSLY (zero host 0x10/0x11 frames) and signals
        the host via async 0x0a status-0x30 events. This handler does NOT host-drive an insert feed;
        the only feed it drives is a runout/jam RETRY (gated by _is_jammed during an active feed
        stall). The no-refill branch presence-DETECTS (0x03 READ_REMAIN / 0x02 READ_MATERIAL) so a
        freshly-inserted-but-not-loaded slot surfaces as 'present, staged short' rather than nothing.
        Buffer all-zero (0x0c) = parked short of the buffer (expected after insert); 'loaded' stays
        False until a LOAD runs."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        if self._is_jammed(a, ch):
            gcmd.respond_info("BOX_CHECK_MATERIAL_REFILL 0x%02x ch=0x%02x: feed stalled -> retry"
                              % (a, ch))
            self.action.ctrl_motor(a, True)
            self._retry_feed(gcmd, a, ch)
        else:
            # PRESENCE DETECT (do NOT drive a feed): the box owns the insert auto-cal. Read the
            # slot's remain byte + material token + buffer to report present/staged-short.
            st = self.action.get_box_state(a)
            # INSERT-EVENT catch-on-existing-0x0a (2026-06-21): this is one of the synchronous 0x0a
            # issue sites, so if the box just reported a status-0x30 insert push, refresh the whole
            # slot cache here (all-slot 0x02/0x03). Non-fatal: _check_insert_event swallows errors
            # and does NOT alter the refill decision below (it only updates self.slots for the panel).
            self._check_insert_event(a, st)
            remain = self.action.read_remain(a, ch)
            material = self.action.read_material(a, ch)
            buf = self.action.get_buffer_state(self.action.buffer_node_addr(ch))
            # BOX-G2 fix (2026-07-03): mask-aware, 0xff-sentinel-aware presence (the old
            # any(b != 0) counted not-in-mask 0xff sentinels as filament on an empty slot).
            present = self._masked_presence(material, remain, ch)
            # Fold this targeted per-channel read into the slot cache so the panel reflects it too
            # (additive; self.slots is the get_status source). ch is the slot bitmask for THIS tool.
            self._ingest_slot_reads(material, remain, ch)
            staged_short = (buf is not None and buf.get("empty"))
            gcmd.respond_info(
                "BOX_CHECK_MATERIAL_REFILL 0x%02x ch=0x%02x: state=%s present=%s remain=%s "
                "material=%s buffer=%s (no refill needed; insert feed is autonomous)"
                % (a, ch, st["raw"] if st else "no-resp", present, remain,
                   (material or "no-resp"),
                   ("parked-short" if staged_short else (buf["bytes"] if buf else "no-resp"))))

    # ================= TOOL-CHANGE ORCHESTRATION (wire-locked sequence) =================
    # Clean-room note: this orchestration was implemented ENTIRELY from the decoded WIRE SPEC
    # (captures/cfs-re/cfs_func_code_map_2026-06-09.md "Tool-change choreography (wire order,
    # locked 2026-06-09)" + cfs_toolchange_reconfirm_2026-06-19.md "What it confirms"). It was
    # NOT derived from box_control.pyc / box_wrapper.so -- the behavioral source is the wire
    # captures of real multi-color prints (1-hot slot bitmask, EXTRUDE 0x10 ramp 0000/0400/0500/
    # 0600/0703, RETRUDE 0x11 [slot,phase], SET_BOX_MODE 0x04 [slot,0x00]). Every func code is
    # already in the BoxAction primitive layer above; this method only SEQUENCES them.
    #
    # The locked wire order (2026-06-19 reconfirm line 14, 2026-06-09 map lines 179-183) for a
    # change from the current tool to a requested tool, end to end:
    #   1. SET_BOX_MODE 0x04 enter-feed            -> action.enter_feed_mode (00 01)
    #   2. GET_HARDWARE_STATUS 0x08                 -> action.get_hardware_status / _wait_ready
    #   3. RETRUDE 0x11 current slot, phase 00 then 01 (unload the OLD tool)
    #   4. CTRL_CONNECTION_MOTOR_ACTION 0x0f engage -> action.ctrl_motor(True)
    #   5. EXTRUDE 0x10 new slot through the phased ramp 0000/0400/0500(+wheel poll)/0600/0703
    #   6. CUT_STATE 0x05 read                      -> action.cut_state
    #   7. SET_BOX_MODE 0x04 per-channel [slot,0x00] (enter print mode for the NEW slot)
    #   8. MEASURING_WHEEL 0x0e verify (x6 on the wire) -> action.measuring_wheel
    #   9. CTRL_CONNECTION_MOTOR_ACTION 0x0f release -> action.ctrl_motor(False)
    #
    # VERIFICATION HONESTY: OFFLINE-ONLY. The func codes + slot model are wire-confirmed across
    # two independent captures (06-09, 06-19) but this SEQUENCING has NOT been run on hardware.
    # The retract/feed EXTRUDER MOTION lengths come from the operator's [box] config. A wrong
    # current-tool, a missing config value, or a silent CFS are all handled (logged, bounded,
    # tolerant) but NOT a substitute for a supervised first run. See the per-step notes.
    #
    # DEFERRED (honestly stubbed -- NOT faked; see the per-token stubs via _make_stub):
    #   - FULL per-slot Tn/Tnn MATERIAL MODEL (BOX_MODIFY_TN / _DATA / _INNER_DATA,
    #     BOX_SHOW_TNN_INNER_DATA, BOX_UPDATE_SAME_MATERIAL_LIST, BOX_GET_GCODE_USED_TNN). This
    #     orchestration takes a SLOT (1-hot channel) directly; it does not yet map a Tnn material
    #     identity -> slot, per-slot color/material/remain bookkeeping, or same-material dedup. The
    #     0x02 slot-material string read EXISTS (get_filament_sensor_state) but is not parsed into
    #     a model. -> needs the full BoxState Tn_data model (box_wrapper.so has 23 methods).
    #   - ~18 PER-FAILURE-CLASS RETRY STATE MACHINES. We implement ONE bounded jam-recovery path
    #     (_retry_feed via BOX_TNN_RETRY_PROCESS / BOX_ERROR_RESUME_PROCESS) and the change here
    #     SURFACES (does not auto-recover) cut-unconfirmed / feed-unconfirmed / silent-CFS. The
    #     stock per-error-code recovery matrix (each ERR_NUM_* class -> its own retry choreography)
    #     is NOT ported. -> needs the failing-case wire captures (e.g. the 0x05 failing-cut
    #     counter-example is still uncaptured per the 06-09 map).
    #   - FLUSH-VOLUME MATH (material_volume_to_length / cal_flush_list / get_flush_temp). The
    #     change flush (BOX_MATERIAL_CHANGE_FLUSH) purges a single FIXED length from [box] config;
    #     it does NOT compute the per-transition purge volume from the from/to material colors. The
    #     flush is a run of 0x10 EXTRUDE on the wire (no dedicated func), so the GAP is the host
    #     MATH, not a protocol code. -> needs the slicer's per-change flush table / the stock math.

    # Number of MEASURING_WHEEL verify polls after the load (the wire shows 6 during feed verify).
    WHEEL_VERIFY_POLLS = 6
    # Dwell (s) between the EXTRUDE ramp's 0500 measure stage and its wheel poll, and between the
    # post-load wheel-verify polls. Host-timed; the box paces the actual feed.
    WHEEL_POLL_DWELL = 0.3

    def _extrude_ramp_with_wheel(self, addr, channel):
        """Run the 0x10 EXTRUDE load ramp for `channel`, polling 0x0e MEASURING_WHEEL on the
        0500 measure stage exactly as the wire shows (the 0500 stage streams the wheel word).
        Returns (stages_acked, list_of_wheel_readings). Tolerant of a silent CFS (None reads).

        Wire (06-09 map line 173-177, 06-19 reconfirm line 14): stage bytes 0000 / 0400 / 0500
        (measure, returns a wheel-style RX) / 0600 / 0703. We poll the wheel on the 0500 stage."""
        acked = 0
        wheel = []
        for stage in EXTRUDE_LOAD_RAMP:
            resp = self.action.extrude(addr, channel, stage)
            if resp is not None:
                acked += 1
            # The 0500 measure stage is where the wire streams the encoder word. EXTRUDE_LOAD_RAMP
            # entry [0x05, 0x00] is that stage -- poll the wheel right after it.
            if list(stage) == [0x05, 0x00]:
                w = self.action.measuring_wheel(addr)
                if w is not None:
                    wheel.append(w)
                self.gcode.run_script_from_command("G4 P%d" % int(self.WHEEL_POLL_DWELL * 1000))
        return acked, wheel

    def _verify_feed_wheel(self, addr, polls=None):
        """Post-load MEASURING_WHEEL verification: poll 0x0e `polls` times (wire shows 6) and
        report whether the encoder advanced (filament fed). Returns the list of readings.

        NOTE: the 0x0e decode scale (counts-per-mm) is NOT locked (06-19 reconfirm: byte order
        is settled big-endian, but integer-vs-float32 and the scale need a controlled feed). So
        we only assert MONOTONIC ADVANCE here (a strictly increasing accumulator == feed seen),
        not an absolute fed-length, and we do NOT gate the change on a magnitude. The host
        filament_switch_sensor is the authoritative did-it-reach-the-nozzle backstop."""
        if polls is None:
            polls = self.WHEEL_VERIFY_POLLS
        readings = []
        for _ in range(polls):
            w = self.action.measuring_wheel(addr)
            if w is not None:
                readings.append(w)
            self.gcode.run_script_from_command("G4 P%d" % int(self.WHEEL_POLL_DWELL * 1000))
        advanced = len(readings) >= 2 and readings[-1] > readings[0]
        return readings, advanced

    def _change_tool(self, gcmd, addr, from_channel, to_channel):
        """The complete single tool-change orchestration realizing the wire-locked sequence
        (see the section header for the full 9-step wire order). Drives the BoxAction primitives
        in order, interleaving the host-side extruder motion for the OLD-tool retract and the
        NEW-tool feed (lengths from [box] config). Returns True if the sequence completed without
        an abort condition (loaded-confirmed); False if a guarded step bailed (silent CFS / cut
        unconfirmed / feed unconfirmed). NEVER blind-feeds: gated by the same SAFETY rails as the
        per-op handlers (melt floor, feed clamp, load gate).

        SAFETY: this runs in GCODE/macro context (pause allowed), so blocking RS485 + run_script
        is legal here -- it is NEVER called from _handle_ready. The cut itself is delegated to
        cmd_BOX_CUT_MATERIAL, which HARD-ABORTS if no cutter switch_pin is configured."""
        same = (from_channel == to_channel)
        try:
            to_tool = channel_to_tool(to_channel)
        except ValueError:
            to_tool = None
        gcmd.respond_info(
            "BOX_CHANGE_TOOL: addr=0x%02x from ch=0x%02x -> to ch=0x%02x (T%s)%s "
            "[HARDWARE-PENDING -- supervised run only]"
            % (addr, from_channel, to_channel,
               to_tool if to_tool is not None else "?",
               " [no-op: same slot]" if same else ""))

        # STEP 1: SET_BOX_MODE 0x04 enter-feed (00 01) -- enter the feed/change mode.
        self.action.enter_feed_mode(addr)

        # STEP 2: GET_HARDWARE_STATUS 0x08 -- pre-flight: is the box reachable/ready before we
        # start? This is the ENTRY check (no feed in progress yet), so use feeding=False with a
        # BOUNDED timeout: an absent box at entry should fail fast, not wait the full feed budget.
        # The per-feed waits later (STEP 3/5) are the busy-tolerant ones. (BUG-2: the old version
        # bailed after 3 silent reads as 'dead' even here; now both paths are timeout-based and the
        # feed paths tolerate the box going quiet while it works.)
        if not self._wait_ready(addr, 0x00, feeding=False, timeout_s=6.0):
            gcmd.respond_info("BOX_CHANGE_TOOL: box not reachable/ready at entry (silent for the "
                              "pre-flight window) -- aborting change, leaving the machine where it "
                              "is. Operator: check the CFS connection.")
            return False

        # SAME-SLOT SHORT-CIRCUIT (2026-06-20): if the requested slot is already the current one,
        # the entry ready-check above has already confirmed the box is reachable/ready -- there is
        # nothing to unload or re-load. Running the full retrude/engage/extrude-ramp/wheel-verify/
        # release on an already-loaded slot would needlessly retrude+re-feed the SAME filament
        # (a wasteful, potentially jam-inducing no-op; note BOX_CHANGE_TOOL does not itself cut).
        # Short-circuit idempotently: log and return
        # True (success -- the toolhead is already on the requested slot). _cur_channel is already
        # this slot, so no state change is needed.
        if same:
            self._cur_channel = to_channel
            gcmd.respond_info("BOX_CHANGE_TOOL: requested slot ch=0x%02x is already the current "
                              "tool -- no change needed (box ready). Skipping the load choreography."
                              % to_channel)
            logging.info("box(open): BOX_CHANGE_TOOL same-slot short-circuit ch=0x%02x (idempotent)",
                         to_channel)
            return True

        # STEP 3: RETRUDE 0x11 the CURRENT slot -- unload the OLD tool from the box side via the
        # bounded 0x11 POLLED PULL LOOP (completion gated by the 0x11 reply status), interleaved with
        # the host extruder retract (Tn_retrude). Skipped if same slot (nothing to unload).
        # UNLOAD FIX (2026-06-21): was fire-once + LOAD-oriented _wait_ready (which an unload never
        # satisfies) with no status read; now the same bounded-hybrid loop + melt-floor guard as
        # cmd_BOX_RETRUDE_MATERIAL. A genuine jam raises a recoverable gcmd.error (panel-retry OK).
        if not same:
            retr = self._pf("Tn_retrude")
            retr_v = self._pf("Tn_retrude_velocity")
            self._retrude_melt_guard(gcmd)                      # M109 -- hot enough to pull
            self._retrude_pull_loop(gcmd, addr, from_channel)  # 0x11 prime + bounded pull loop
            if retr is not None and retr_v is not None:
                self.gcode.run_script_from_command("M83")
                self.gcode.run_script_from_command("G1 E%.3f F%.0f" % (retr, retr_v))
            else:
                gcmd.respond_info("BOX_CHANGE_TOOL: no Tn_retrude/_velocity in [box] -- box-bus "
                                  "retract ran, extruder retract motion skipped.")

        # STEP 4: CTRL_CONNECTION_MOTOR_ACTION 0x0f engage -- engage the feeder motor for the load.
        self.action.ctrl_motor(addr, True)

        # STEP 5: EXTRUDE 0x10 the NEW slot through the phased ramp (0000/0400/0500+wheel/0600/0703).
        # STOCK-FIDELITY (2026-06-22, cfs_stock_load_timing): the ready gate is a SINGLE one-shot
        # 0x08 ping, NOT a busy-poll. Removed the _wait_ready 90s loop here too (same fabricated
        # busy-poll as the per-op LOAD handlers -- a busy box stays silent so it burned the full
        # budget). The real per-stage pacing is the 0x10 blocking reply (extrude() timeout=15s) the
        # ramp helper already does. Fire-and-log the ping; proceed regardless (stock behavior).
        flag = self.action.get_hardware_status(addr, 0x00)
        logging.info("box(open): BOX_CHANGE_TOOL load ready-ping 0x08 -> %s (one-shot, proceeding)",
                     ("0x%02x" % flag) if flag is not None else "no-resp")
        acked, ramp_wheel = self._extrude_ramp_with_wheel(addr, to_channel)
        gcmd.respond_info("BOX_CHANGE_TOOL: load ramp %d/%d stages acked, ramp-wheel=%s"
                          % (acked, len(EXTRUDE_LOAD_RAMP), ramp_wheel if ramp_wheel else "n/a"))

        # STEP 6: CUT_STATE 0x05 read -- BOX_CHANGE_TOOL does NOT itself cut. The caller/macro MUST
        # run the mechanical cut (BOX_CUT_MATERIAL) BEFORE invoking BOX_CHANGE_TOOL; here we only
        # READ cut-state per the wire order. A non-0x00 / None is surfaced, NOT silently treated as
        # success. (Invoking BOX_CHANGE_TOOL without a prior cut loads new filament against an uncut
        # old strand -- the operator/integrator owns the cut.)
        cs = self.action.cut_state(addr)
        if cs is None:
            gcmd.respond_info("BOX_CHANGE_TOOL: cut_state 0x05 NO RESPONSE (silent CFS) -- "
                              "cut UNCONFIRMED. Operator: verify the cut.")
        elif not cs:
            gcmd.respond_info("BOX_CHANGE_TOOL: cut_state 0x05 NOT-OK -- a persisting non-zero "
                              "indicates the cut was not detected (06-19: loose pin / missed cut). "
                              "Operator: inspect before continuing.")

        # STEP 7: SET_BOX_MODE 0x04 per-channel [slot, 0x00] -- enter print mode for the NEW slot
        # (wire 06-19 line 51: observed 01 00 / 02 00 / 04 00 = [slot_bitmask][0x00]).
        self.action.set_print_mode(addr, to_channel)

        # STEP 8: MEASURING_WHEEL 0x0e verify (x6) -- confirm the feed advanced the encoder.
        readings, advanced = self._verify_feed_wheel(addr)
        gcmd.respond_info("BOX_CHANGE_TOOL: wheel-verify %s (%s)"
                          % ("ADVANCED" if advanced else "no advance / silent",
                             "readings=%s" % readings if readings else "no wheel reads"))

        # STEP 9: CTRL_CONNECTION_MOTOR_ACTION 0x0f release -- release the feeder motor.
        self.action.ctrl_motor(addr, False)

        # Final load gate: confirm the box state word reads LOADED (0x1a20). A loaded read OR a
        # wheel that advanced is our best-effort "feed reached the box". The host filament switch
        # is the authoritative nozzle-side backstop (it is what paused the 06-09 print).
        st = self.action.get_box_state(addr)
        loaded = bool(st and st.get("loaded"))
        if loaded or advanced:
            self._cur_channel = to_channel
            gcmd.respond_info("BOX_CHANGE_TOOL: change to ch=0x%02x complete (state=%s, wheel=%s). "
                              "Toolhead-side feed is gated by [filament_switch_sensor]."
                              % (to_channel, st["raw"] if st else "no-resp",
                                 "advanced" if advanced else "n/a"))
            return True
        # Not confirmed loaded and no wheel advance: do NOT silently claim success. Still update
        # the tracked tool (the box was COMMANDED to the new slot) but flag it loudly so the
        # operator / downstream macro can decide (the 06-09 print PAUSED exactly here on a feed
        # that did not reach the toolhead sensor).
        self._cur_channel = to_channel
        gcmd.respond_info("BOX_CHANGE_TOOL: change to ch=0x%02x COMMANDED but load UNCONFIRMED "
                          "(state=%s, no wheel advance / silent CFS). Operator: verify the new "
                          "filament reached the nozzle before printing." % (to_channel,
                          st["raw"] if st else "no-resp"))
        return False

    def cmd_BOX_CHANGE_TOOL(self, gcmd):
        """BOX_CHANGE_TOOL: the single end-to-end tool-change orchestration entry point.

        The natural slicer-tool-change entry: a slicer Tn / the stock box.cfg
        BOX_LOAD_MATERIAL_WITH_MATERIAL flow resolves to a target slot; this command runs the
        complete wire-locked change from the currently-tracked tool to that slot. Params:
          TOOL=<idx> | TNN=T<idx>... | CHANNEL=0xNN   -- the DESTINATION slot (required form).
          FROM=<idx> | FROM_CHANNEL=0xNN              -- optional explicit source; defaults to the
                                                         currently-tracked channel (self._cur_channel).
          ADDR=<n>                                    -- controller addr (default box_addr=0x01).
        Tracks the current tool in self._cur_channel on success. See _change_tool for the
        9-step wire order and the SAFETY rails."""
        addr = self._addr(gcmd)
        # Capture the SOURCE slot FIRST: _channel_from_gcmd will move self._cur_channel to the
        # destination, so the tracked-current value is only the true source until that point.
        from_channel = None
        # FIX (2026-06-20): wrap the slot-validation so an invalid operator param raises a CLEAN
        # gcmd.error instead of a bare ValueError out of channel_to_tool/tool_to_channel (which
        # surfaces as an ugly internal traceback). Matches the TNN branch in _channel_from_gcmd,
        # which already raises gcmd.error.
        fr = gcmd.get_int("FROM_CHANNEL", None)
        if fr is not None:
            try:
                channel_to_tool(fr)   # validate 1-hot (raises ValueError if not a single slot bit)
            except ValueError as e:
                raise gcmd.error("BOX_CHANGE_TOOL: invalid FROM_CHANNEL=0x%02x (%s)" % (fr, e))
            from_channel = fr
        else:
            ft = gcmd.get_int("FROM", None)
            if ft is not None:
                try:
                    from_channel = tool_to_channel(ft)   # raises ValueError if out of range 0..3
                except ValueError as e:
                    raise gcmd.error("BOX_CHANGE_TOOL: invalid FROM=%r (%s)" % (ft, e))
        if from_channel is None:
            from_channel = self._cur_channel   # the currently-tracked tool
        # Now resolve the DESTINATION (this mutates self._cur_channel; we restore the true tracked
        # value only on a confirmed change inside _change_tool). _channel_from_gcmd validates the
        # TOOL/CHANNEL form: wrap it so an invalid destination param is also a clean gcmd.error
        # (TOOL out of range / CHANNEL not 1-hot raise bare ValueError from tool_to_channel/
        # channel_to_tool; the TNN form already raises gcmd.error itself).
        try:
            to_channel = self._channel_from_gcmd(gcmd)   # resolves TOOL/TNN/CHANNEL, validates 1-hot
        except ValueError as e:
            raise gcmd.error("BOX_CHANGE_TOOL: invalid destination slot (%s)" % (e,))
        self._change_tool(gcmd, addr, from_channel, to_channel)

    def _run_box_command(self, name, gcmd):
        """Dispatch another BOX_* command through the gcode pipeline, exactly as the stock box.cfg
        macros do (e.g. BOX_MATERIAL_CHANGE_FLUSH -> BOX_GO_TO_EXTRUDE_POS / BOX_NOZZLE_CLEAN). Going
        through run_script_from_command (not a direct method call) means: (a) if a box.cfg
        [gcode_macro] owns the token it runs that macro, and (b) if box.py owns it the registered
        handler runs -- the same resolution the stock host uses. Forwards the ADDR + channel params
        from the current gcmd so the called handler resolves the same controller/slot. Tolerant: a
        failure in an OPTIONAL motion sub-command (position/wipe) must NOT abort the whole flush, so
        it is caught and logged (the purge itself already ran)."""
        args = []
        for key in ("ADDR", "NUM", "TOOL", "CHANNEL", "TNN"):
            val = gcmd.get(key, None)
            if val is not None and str(val) != "":
                args.append("%s=%s" % (key, val))
        cmdline = name + ((" " + " ".join(args)) if args else "")
        try:
            self.gcode.run_script_from_command(cmdline)
        except Exception:
            logging.exception("box(open): sub-command %r failed (non-fatal; flush purge already ran)",
                              cmdline)

    # ---- registration helpers ----
    def _register(self, name, handler):
        # Defensive registration. box.cfg defines several BOX_* tokens as [gcode_macro]s and
        # some wrap an existing command via rename_existing. If box.py registers a name a macro
        # already owns, gcode.register_command aborts klippy at load. Mirror gcode.py's own
        # collision check and skip: the macro carries the real motion g-code, this token defers
        # to it. Revert: replace the body with a bare
        # self.gcode.register_command(name, handler, desc="box(open): " + name).
        ready = getattr(self.gcode, "ready_gcode_handlers", None)
        if ready is not None and name in ready:
            logging.info("box(open): %s already registered (a macro/module owns it) -- skip", name)
            self._skipped.append(name)
            return
        self.gcode.register_command(name, handler, desc="box(open): " + name)

    def _make_stub(self, name):
        def _stub(gcmd):
            logging.info("box(open): %s (stub -- choreography/func-code still pending CFS capture) %s",
                         name, gcmd.get_commandline())
        return _stub

    def get_status(self, eventtime):
        # Stock-compatible status shape so the Creality touchscreen + Moonraker (which read
        # printer.box.state and printer.box.T1..T4.*) render the CFS panel. The open-port keys
        # (online/box_count/current_channel) are KEPT for back-compat. Per-slot detail fields are
        # emitted at the stock disconnect-defaults until the RFID/version/remain caches are wired
        # in -- the structural key-set is what makes the panel reappear. Shape confirmed
        # 2026-06-20 from stock klippy.log get_status dumps + the master-server boxParam consumer
        # + the box_wrapper.so string table (box_wrapper.cython-api.md get_status). Refs only
        # self.online / self.box_count / self._cur_channel / self.slots (all always present), so it
        # cannot raise in the Moonraker poll path.
        #
        # SLOT-STATE WIRING (2026-06-21, cfs.insert-event-slot-state.protocol-decode.md): the
        # touchscreen panel is per-BOX (Tn) with FOUR sub-slots A/B/C/D -- the same shape as the
        # `map` key set ("T1A".."T1D"). So the 4-element per-slot arrays (material_type, remain_len,
        # color_value, vender, change_color_num) are indexed by slot 0..3 within the box, and we now
        # source slots 0..3 of the SINGLE controller (box index 0) from self.slots. The whole-box
        # `state`/`filament_detected` reflect 'any slot present'. This is the addr-vs-slot fix too:
        # the Hi is single-controller (one box), so only box index 0 carries slot data; higher
        # boxes stay at disconnect-defaults. Additive: the key-set is identical to before; only the
        # SOURCE of the per-slot fields changes from hard-coded "-1" to self.slots.
        def _tn(box_idx):
            # box_idx 0 = the single Hi controller (addr 0x01). Slots A/B/C/D = self.slots[0..3].
            connected = bool(self.online.get(0x01)) if box_idx == 0 else False
            slots = [self.slots.get(i) if box_idx == 0 else None for i in range(4)]
            any_present = any(bool(s and s.get("present")) for s in slots)
            def _mat(s):
                return s.get("material", "-1") if (s and s.get("present")) else "-1"
            def _rem(s):
                return str(s.get("remain", -1)) if (s and s.get("present")) else "-1"
            return {"state": "connect" if connected else "None",
                    "filament": "None", "temperature": "None", "dry_and_humidity": "None",
                    "filament_detected": "1" if any_present else ("0" if connected else "None"),
                    "measuring_wheel": "None",
                    "version": "-1", "sn": "-1", "mode": "-1",
                    "vender": ["-1", "-1", "-1", "-1"],
                    "remain_len": [_rem(slots[0]), _rem(slots[1]), _rem(slots[2]), _rem(slots[3])],
                    "color_value": ["-1", "-1", "-1", "-1"],
                    "material_type": [_mat(slots[0]), _mat(slots[1]), _mat(slots[2]), _mat(slots[3])],
                    "uuid": "None", "change_color_num": ["-1", "-1", "-1", "-1"]}
        cnt = self.box_count if self.box_count else 1
        return {
            # ---- stock flat keys the touchscreen / Moonraker read ----
            "filament": 1,
            "state": "connect" if any(self.online.values()) else "disconnect",
            "auto_refill": 1,
            "enable": 1,
            "filament_useup": 1,
            "same_material": [],
            "map": {"T%d%s" % (b, s): "T%d%s" % (b, s)
                    for b in range(1, cnt + 1) for s in ("A", "B", "C", "D")},
            "T1": _tn(0), "T2": _tn(1), "T3": _tn(2), "T4": _tn(3),
            "cut_state": True,
            # ---- open-port keys kept for back-compat ----
            "online": {("box%d" % a): (v["raw"] if v else "?") for a, v in self.online.items()},
            "box_count": self.box_count,
            "current_channel": self._cur_channel,
            # Insert-cal stall diagnostic (2026-06-21, cfs.insert-cal-choreography decode). Additive
            # open-port key: which (if any) boxes are wedged mid-cal (STATUS 0x16/d3=0x04). Lets a
            # panel/operator distinguish 'box stalled internally' from 'no box present'. Box-internal
            # wedge -- no host feed is driven (see _note_cal_stall); empty dict = none stalled.
            "cal_stalled": {("box%d" % a): True for a, v in self._cal_stalled.items() if v},
        }


def load_config(config):
    return MultiColorMeterialBoxWrapper(config)
