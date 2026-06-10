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
CMD_GET_RFID           = None   # [WIRE-CANDIDATE / UNKNOWN] not on the wire this print (no tag reads); likely a
                                #   0x06 sub-index on the Hi. *** DIVERGES from CAN binary: there get_rfid=0x02 (a
                                #   number the Hi uses for slot-material, see CMD_GET_FILAMENT_SENSOR_STATE). Do NOT
                                #   adopt 0x02 or 0x06 from the CAN binary -- confirm with a live Hi RS-485 read.
                                #   The 0x06 binding is the weakest of all (no Hi wire sample) -> hard GAP.
CMD_EXTRUDE2_PROCESS   = None   # host-side wrapper over 0x10/0x0f; not isolated on this wire.
CMD_TIGHTEN_UP_ENABLE  = None   # not isolated on this wire.

# Box state word (CONFIRMED 2026-06-08). The state word is 2 bytes: hi (0x1a) + lo (toggles).
BOX_STATE_HI       = 0x1A
BOX_STATE_LO_LOADED  = 0x20   # filament loaded / settled
BOX_STATE_LO_FEEDING = 0x1F   # filament feeding (in motion, not yet loaded)

# 0x10 EXTRUDE load ramp stages (CONFIRMED 2026-06-08): the per-load stage bytes that follow
# the channel byte. From the wire: [ch]00 -> [ch]0400 -> [ch]0500 -> [ch]0600 -> [ch]0703.
# Each is a list of the data BYTES AFTER the channel byte.
EXTRUDE_LOAD_RAMP = [[0x00], [0x04, 0x00], [0x05, 0x00], [0x06, 0x00], [0x07, 0x03]]
# 0x11 RETRUDE Tn-retract steps (CONFIRMED 2026-06-08): [ch]00 -> [ch]01 (the 2-step retract).
RETRUDE_STEPS = [[0x00], [0x01]]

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
    def get_box_state(self, addr):
        """0x0a GET_BOX_STATE. RX state word [hi, lo, ..]; hi=0x1a, lo 0x20=loaded/0x1f=feeding.
        Returns {"hi","lo","loaded","feeding","raw"} or None on no-response.
        *** This is the fix for the scaffold's 0x08 bug: 0x08 was GET_HARDWARE_STATUS. ***"""
        resp = self._send(addr, CMD_GET_BOX_STATE)
        d = self._payload(resp)
        if d is None or len(d) < 2:
            return None
        hi, lo = d[0], d[1]
        return {"hi": hi, "lo": lo,
                "loaded":  (hi == BOX_STATE_HI and lo == BOX_STATE_LO_LOADED),
                "feeding": (hi == BOX_STATE_HI and lo == BOX_STATE_LO_FEEDING),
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
        """0x0e MEASURING_WHEEL. data=[0x01]; RX 4-byte monotonic encoder. Returns the int
        accumulator (big-endian over 4 bytes) or None. CONFIRMED 2026-06-08."""
        resp = self._send(addr, CMD_MEASURING_WHEEL, [0x01])
        d = self._payload(resp)
        if d is None or len(d) < 4:
            return None
        return (d[0] << 24) | (d[1] << 16) | (d[2] << 8) | d[3]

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

    def cut_state(self, addr):
        """0x05 CUT_STATE. WIRE-CONFIRMED on the Hi RS-485 wire 2026-06-09 (CRC-verified); the
        CAN-build binary uses a DIFFERENT number for this function -- do not cross-use. RX data
        0x00 = cut OK, 0x01 = cut state set (both seen on a real cut at 01:28).
        Returns True if RX first byte == 0x00, False if non-zero, None on no-response.
        SAFETY: the FULL cut sequence (a failing-cut counter-example, full data semantics) is still
        uncaptured, so a None or a non-0x00 here is treated as 'cut not confirmed' by the choreography
        (it logs and lets the operator decide; it does NOT proceed silently as if cut succeeded)."""
        resp = self._send(addr, CMD_CUT_STATE)
        d = self._payload(resp)
        if d is None or len(d) < 1:
            return None
        return d[0] == 0x00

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

    def enter_feed_mode(self, addr):
        """Enter feed mode: wire shows `04 0001` = [0x00][0x01]."""
        resp = self._send(addr, CMD_SET_BOX_MODE, [0x00, 0x01])
        return resp is not None

    def ctrl_motor(self, addr, engage):
        """0x0f CTRL_CONNECTION_MOTOR_ACTION. 0x01 engage feeder, 0x00 release. CONFIRMED 2026-06-08."""
        resp = self._send(addr, CMD_CTRL_CONNECTION_MOTOR_ACTION, [0x01 if engage else 0x00])
        return resp is not None

    def set_pre_loading(self, addr, arm):
        """0x0d SET_PRE_LOADING. 0f00 arm at start-print, 0f01 disarm at end. CONFIRMED 2026-06-08.
        arm True -> [0x0f, 0x00]; arm False -> [0x0f, 0x01]."""
        resp = self._send(addr, CMD_SET_PRE_LOADING, [0x0F, 0x00 if arm else 0x01])
        return resp is not None

    # ---- extrude / retrude (channel = slot bitmask) ----
    def extrude(self, addr, channel, stage_bytes):
        """0x10 EXTRUDE. data=[channel]+stage_bytes. stage_bytes is one entry of EXTRUDE_LOAD_RAMP
        (e.g. [0x00], [0x04,0x00], [0x07,0x03]). CONFIRMED 2026-06-08. Returns the resp or None."""
        return self._send(addr, CMD_EXTRUDE_PROCESS, [channel] + list(stage_bytes), timeout=0.5)

    def extrude_load_ramp(self, addr, channel):
        """Run the full decoded load ramp 00,0400,0500,0600,0703 for one channel. Returns the
        number of stages that got a response (best-effort; tolerant of silence)."""
        ok = 0
        for stage in EXTRUDE_LOAD_RAMP:
            if self.extrude(addr, channel, stage) is not None:
                ok += 1
        return ok

    def retrude(self, addr, channel, step_bytes):
        """0x11 RETRUDE. data=[channel]+step_bytes ([0x00] then [0x01]). CONFIRMED 2026-06-08."""
        return self._send(addr, CMD_RETRUDE_PROCESS, [channel] + list(step_bytes), timeout=0.5)

    def retrude_steps(self, addr, channel):
        """Run the 2-step Tn retract (0100 then 0101) for one channel. Returns stages that responded."""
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
    "BOX_TN_EXTRUDE", "BOX_NOZZLE_CLEAN", "BOX_BLOW",
]


class MultiColorMeterialBoxWrapper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")

        # Clean-room note (2026-06-06): this stores the OPERATOR'S OWN values from
        # their printer.cfg [box] section (config.get returns the user's config
        # strings), captured so Klipper's strict config-option check passes and so
        # the values are available for the cut->retract->extrude->flush choreography.
        # These are user-supplied config strings, NOT protocol bytes and NOT any
        # fragment copied from Creality's box_wrapper.so -- the [box] option NAMES come
        # from the stock box.cfg config surface, the VALUES are whatever the user set.
        self.params = {}
        for opt in config.get_prefix_options(""):
            try:
                self.params[opt] = config.get(opt)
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
            "BOX_SET_TEMP": self.cmd_BOX_SET_TEMP,
            "BOX_SAVE_FAN": self.cmd_BOX_SAVE_FAN,
            "BOX_RESTORE_FAN": self.cmd_BOX_RESTORE_FAN,
            "BOX_GO_TO_EXTRUDE_POS": self.cmd_BOX_GO_TO_EXTRUDE_POS,
            "BOX_MOVE_TO_SAFE_POS": self.cmd_BOX_MOVE_TO_SAFE_POS,
            # --- error / jam / retry (decoded 2026-06-08) ---
            "BOX_ERROR_CLEAR": self.cmd_BOX_ERROR_CLEAR,
            "BOX_ERROR_RESUME_PROCESS": self.cmd_BOX_ERROR_RESUME_PROCESS,
            "BOX_TNN_RETRY_PROCESS": self.cmd_BOX_TNN_RETRY_PROCESS,
            "BOX_CHECK_MATERIAL_REFILL": self.cmd_BOX_CHECK_MATERIAL_REFILL,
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
            "CUT_POS_DETECT": self._make_stub("CUT_POS_DETECT"),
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
        self.reactor.register_callback(self._deferred_probe)

    # Bounded boot-probe retry (never busy-waits, never blocks klippy:ready -- each attempt is a
    # separate reactor callback PROBE_RETRY_DELAY apart).
    PROBE_RETRY_MAX = 8         # ~ up to 8 attempts
    PROBE_RETRY_DELAY = 1.0     # seconds between attempts (re-armed via reactor timer)

    def _deferred_probe(self, eventtime):
        # Runs as a reactor callback (post-ready, no assert_no_pause), so the blocking
        # get_box_state reads are legal here. Probe every not-yet-connected box; for each that
        # answers, run the connect-init burst (which reads the uniid and emits
        # box:device_present so auto_addr can enroll it). Re-arm for any box still silent, up to
        # PROBE_RETRY_MAX, so a single contended-boot None does not permanently skip the enroll.
        self._probe_attempts += 1
        for addr in range(ADDR_BOX_MIN, self.box_count + 1):
            if addr in self._connected:
                continue
            st = self.action.get_box_state(addr)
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

    def _connect_init(self, addr):
        # Stock connect-init burst, wire-faithful to cfs_bus_tap_boot_2026-06-08.log
        # t=2215-2220 (the stock connect against box addr 0x01):
        #   0x04 0001   SET_BOX_MODE enter-feed   ([mode=0x00][channel=0x01])
        #   0x0d 0001   SET_PRE_LOADING data 00 01
        #   0x14        GET_VERSION_SN            (RX SN string)
        #   0x08 00     GET_HARDWARE_STATUS ch=0  (RX 07 ready)
        #   0x0d 0f01   SET_PRE_LOADING data 0f 01
        #   0x0d 0f02   SET_PRE_LOADING data 0f 02
        # This is the startup init that advances the box state word 0x1a1f (feeding) ->
        # 0x1a20 (loaded). NOTE: this module adds NO heartbeat timer -- the continuous
        # 0xa1/0xa2 heartbeat is auto_addr's job (the PRIMARY motor_control fix), not box.py's.
        # BOOT-SAFE: this runs inside _deferred_probe, a deferred reactor callback (post-ready,
        # pause allowed) -- no blocking I/O is moved into klippy:ready. SILENT-CFS TOLERANT:
        # every action method below returns None/False on no-response and BoxAction._send
        # swallows transport exceptions, so a box that goes quiet mid-burst never crashes klippy.
        # The three SET_PRE_LOADING data payloads (0001 / 0f01 / 0f02) are sent via the action's
        # raw _send so the exact wire bytes are reproduced (the typed set_pre_loading(arm) helper
        # only covers 0f00/0f01 and is left untouched for the choreography path). Revert: delete
        # this method and the _connect_init(addr) call in _deferred_probe.
        try:
            self.action.enter_feed_mode(addr)                      # 0x04 0001
            self.action._send(addr, CMD_SET_PRE_LOADING, [0x00, 0x01])  # 0x0d 0001
            sn = self.action.get_version_sn(addr)                  # 0x14
            hw = self.action.get_hardware_status(addr, 0x00)       # 0x08 00
            self.action._send(addr, CMD_SET_PRE_LOADING, [0x0F, 0x01])  # 0x0d 0f01
            self.action._send(addr, CMD_SET_PRE_LOADING, [0x0F, 0x02])  # 0x0d 0f02
            st2 = self.action.get_box_state(addr)
            if st2 is not None:
                self.online[addr] = st2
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

    # ---- param helpers ----
    def _addr(self, gcmd):
        # The CONTROLLER bus address. Defaults to self.box_addr (config box_addr, default 1).
        # *** SINGLE-CONTROLLER ADDRESSING: this is the controller addr (0x01 on the Hi), NOT the
        # slot -- the slot is the data-byte bitmask resolved by _channel_from_gcmd(). See the
        # wire-pinned comment in __init__ (box_addr) before changing this to per-channel. ***
        return gcmd.get_int("ADDR", gcmd.get_int("NUM", self.box_addr),
                            minval=ADDR_BOX_MIN, maxval=ADDR_BOX_MAX)

    def _pf(self, key, default=None, cast=float):
        """Read a [box] config value (stored as a string in self.params) and cast it.
        Returns default if absent/unparseable. SAFETY: motion values come from here; a
        missing one falls back to default rather than crashing mid-move."""
        raw = self.params.get(key)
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
            # TNN like 'T1A' -> the digit after 'T' is the tool index.
            digits = "".join(c for c in tnn if c.isdigit())
            if digits == "":
                raise gcmd.error("BOX: cannot parse channel from TNN=%r" % (tnn,))
            self._cur_channel = tool_to_channel(int(digits[0]))
            return self._cur_channel
        return self._cur_channel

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
        a = self._addr(gcmd)
        s = self.action.get_filament_sensor_state(a)
        gcmd.respond_info("BOX_GET_FILAMENT_SENSOR_STATE 0x%02x -> %s (CANDIDATE 0x02)" % (a, s or "NO RESPONSE"))

    def cmd_BOX_GET_REMAIN_LEN(self, gcmd):
        a = self._addr(gcmd)
        r = self.action.get_remain_len(a)
        gcmd.respond_info("BOX_GET_REMAIN_LEN 0x%02x -> %s (CANDIDATE 0x03)" % (a, r if r is not None else "NO RESPONSE"))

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
        gcmd.respond_info("BOX_CUT_STATE 0x%02x -> %s (CANDIDATE 0x05)" % (a, txt))

    def cmd_BOX_SET_BOX_MODE(self, gcmd):
        a = self._addr(gcmd)
        mode = gcmd.get_int("MODE", 0, minval=0, maxval=255)
        ch = gcmd.get_int("CHANNEL", 0x00, minval=0, maxval=255)
        ok = self.action.set_box_mode(a, mode, ch)
        gcmd.respond_info("BOX_SET_BOX_MODE 0x%02x mode=0x%02x ch=0x%02x -> %s"
                          % (a, mode, ch, "ok" if ok else "no-resp"))

    def cmd_BOX_SET_PRE_LOADING(self, gcmd):
        a = self._addr(gcmd)
        # ACTION=RUN (box.cfg BOX_INFO_REFRESH) arms; ENABLE=0 disarms.
        action = gcmd.get("ACTION", None)
        arm = True
        if action is not None:
            arm = (str(action).upper() == "RUN")
        else:
            arm = bool(gcmd.get_int("ENABLE", 1, minval=0, maxval=1))
        ok = self.action.set_pre_loading(a, arm)
        gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x arm=%s -> %s" % (a, arm, "ok" if ok else "no-resp"))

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

    def _wait_ready(self, addr, channel=0x00, tries=60, dwell=0.3, max_silent=3):
        """Poll 0x08 GET_HARDWARE_STATUS until the box reports ready, or give up.
        Returns True if ready seen, False on timeout/silence.

        MAJOR-1 fix (2026-06-08): distinguish a None read (NO RESPONSE -- box absent/dead/
        dropped reply) from a busy read (0x01). The ready handshake resolves in ~1 poll on the
        wire, so a few CONSECUTIVE None reads means the box is NOT responding, not 'busy'. We
        bail after `max_silent` consecutive None reads instead of burning the whole tries x G4
        dwell budget (~18s here, stacking to ~40-50s across the retry path) on a silent bus.
        A busy (0x01) read still dwells and keeps polling up to `tries` (a real box IS working)."""
        silent = 0
        for _ in range(tries):
            flag = self.action.get_hardware_status(addr, channel)
            if flag is None:
                # No response. Count it; bail once we've seen max_silent in a row.
                silent += 1
                if silent >= max_silent:
                    logging.info("box(open): _wait_ready bail -- %d consecutive silent reads "
                                 "from addr 0x%02x (box absent/dead, not busy)", silent, addr)
                    return False
                self.gcode.run_script_from_command("G4 P%d" % int(dwell * 1000))
                continue
            silent = 0
            # 0x07 = ready in the wire trace; 0x01 = busy. Any non-busy responding read = ready.
            if flag != 0x01:
                return True
            self.gcode.run_script_from_command("G4 P%d" % int(dwell * 1000))
        return False

    def cmd_BOX_CUT_MATERIAL(self, gcmd):
        """BOX_CUT_MATERIAL: the cut is MECHANICAL (no box func). Ram the toolhead into the
        cutter microswitch, then confirm via 0x05 cut_state.

        SAFETY (hard guard): if switch_pin (the cutter endstop !nozzle_mcu:PB1) is NOT
        configured, we do NOT blind-ram the toolhead into a fixed Y -- we abort with a
        command_error. A blind ram with no endstop could crash the toolhead into the frame.
        *** HARDWARE-PENDING: the ram move below is a HOMING-STYLE move toward the cutter; the
        exact homing-move primitive Creality uses is NOT on the box bus (it is motion the host
        orchestrates). This implementation does a bounded G-code move to cut_pos_y and relies on
        the microswitch + the operator watching. Wrong cut_pos_y/cut_velocity could miss or
        over-ram the cut. WATCH THIS in the supervised test. ***"""
        a = self._addr(gcmd)
        switch_pin = self.params.get("switch_pin")
        if not switch_pin:
            raise gcmd.error(
                "BOX_CUT_MATERIAL aborted: no [box] switch_pin configured (cutter endstop). "
                "Refusing to blind-ram the toolhead. Configure switch_pin (e.g. !nozzle_mcu:PB1).")
        pre_x = self._pf("pre_cut_pos_x")
        pre_y = self._pf("pre_cut_pos_y")
        cut_y = self._pf("cut_pos_y")
        cut_v = self._pf("cut_velocity")
        x_max = self._pf("check_cut_pos_x_max")
        if None in (pre_x, pre_y, cut_y, cut_v):
            raise gcmd.error(
                "BOX_CUT_MATERIAL aborted: missing [box] cut geometry "
                "(need pre_cut_pos_x/pre_cut_pos_y/cut_pos_y/cut_velocity).")
        # SAFETY bound: refuse if the requested cut X is beyond the configured max travel.
        if x_max is not None and pre_x > x_max:
            raise gcmd.error("BOX_CUT_MATERIAL aborted: pre_cut_pos_x %.2f > check_cut_pos_x_max %.2f"
                             % (pre_x, x_max))
        gcmd.respond_info("BOX_CUT_MATERIAL: ram to (%.2f,%.2f)->y=%.2f at F%.0f, switch=%s "
                          "[HARDWARE-PENDING -- watch the cut]" % (pre_x, pre_y, cut_y, cut_v, switch_pin))
        # Position over the cutter, then ram into it. The microswitch (switch_pin) stops the cut.
        self.gcode.run_script_from_command("G90")
        self.gcode.run_script_from_command("G0 X%.3f Y%.3f F%.0f" % (pre_x, pre_y, cut_v))
        # The ram into the cutter: move to cut_pos_y. NOTE: a true homing move into switch_pin
        # would be a manual_stepper/endstop move; this G0 relies on the mechanical cutter + the
        # MCU microswitch. Bounded to cut_y from config -- not an open-ended move.
        self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (cut_y, cut_v))
        # Retract back to the pre-cut Y after the cut.
        self.gcode.run_script_from_command("G0 Y%.3f F%.0f" % (pre_y, cut_v))
        # Confirm the cut via 0x05 (CANDIDATE). A None/non-OK is NOT treated as success.
        cs = self.action.cut_state(a)
        if cs is None:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut_state 0x05 NO RESPONSE -- cut UNCONFIRMED "
                              "(CANDIDATE func, silent CFS). Operator: verify the cut visually.")
        elif cs:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut confirmed (0x05 -> 0x00)")
        else:
            gcmd.respond_info("BOX_CUT_MATERIAL: cut_state 0x05 NOT-OK -- cut may have FAILED. "
                              "Operator: inspect before continuing.")

    def cmd_BOX_RETRUDE_MATERIAL(self, gcmd):
        """BOX_RETRUDE_MATERIAL: the 2-step Tn retract on the box bus (0100 then 0101)
        interleaved with hardware-ready waits, PLUS the extruder retract motion
        (Tn_retrude, Tn_retrude_velocity from [box]).

        Wire (tool-change 1): 08 00 (ready) -> 11 0100 -> 08 01 (busy->ready) -> 11 0101."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        retr = self._pf("Tn_retrude")          # e.g. -20 (mm, negative = retract)
        retr_v = self._pf("Tn_retrude_velocity")  # e.g. 600 (mm/min)
        gcmd.respond_info("BOX_RETRUDE_MATERIAL ch=0x%02x Tn_retrude=%s v=%s" % (ch, retr, retr_v))
        # Box-bus retract, step 1 (0100), wait ready, step 2 (0101).
        self._wait_ready(a, 0x00)
        self.action.retrude(a, ch, RETRUDE_STEPS[0])
        self._wait_ready(a, 0x01)
        self.action.retrude(a, ch, RETRUDE_STEPS[1])
        # Extruder retract motion (pulls filament out of the gears). Only if configured.
        if retr is not None and retr_v is not None:
            self.gcode.run_script_from_command("M83")          # relative extrusion
            self.gcode.run_script_from_command("G1 E%.3f F%.0f" % (retr, retr_v))
        else:
            gcmd.respond_info("BOX_RETRUDE_MATERIAL: no Tn_retrude/_velocity in [box] -- "
                              "skipped extruder retract motion (box-bus retract still ran).")

    def cmd_BOX_EXTRUDE_MATERIAL(self, gcmd):
        """BOX_EXTRUDE_MATERIAL: wait ready -> extrude load ramp (00,0400,0500,0600,0703)
        -> cut_state check -> set per-channel print mode.

        Wire (tool-change 1): 08 00 (ready) -> 10 020000 + ramp -> 05 CUT_STATE -> 04 0200."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        gcmd.respond_info("BOX_EXTRUDE_MATERIAL ch=0x%02x: load ramp + set print mode" % ch)
        self._wait_ready(a, 0x00)
        n = self.action.extrude_load_ramp(a, ch)
        cs = self.action.cut_state(a)
        if cs is False:
            gcmd.respond_info("BOX_EXTRUDE_MATERIAL: cut_state 0x05 NOT-OK after load -- inspect.")
        # Enter per-channel print mode (wire: 04 [channel] 00).
        self.action.set_print_mode(a, ch)
        gcmd.respond_info("BOX_EXTRUDE_MATERIAL ch=0x%02x -> %d/%d ramp, print-mode set"
                          % (ch, n, len(EXTRUDE_LOAD_RAMP)))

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
           possibly-empty path. Missing-CFS tolerance is kept (no crash)."""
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
        # LOAD GATE: was the slot actually loaded by the preceding box load? get_box_state
        # 'loaded' (state word 0x1a20) confirms it. A None read = silent CFS (no crash, but we
        # don't trust a blind 140 mm into a possibly-empty path).
        st = self.action.get_box_state(a)
        loaded = bool(st and st.get("loaded"))
        if not loaded:
            probe = min(ext, 20.0)   # shortened probe feed instead of the full blind push
            gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: slot NOT confirmed loaded (state=%s) -- "
                              "shortening blind feed %.1f -> %.1f mm and warning. Operator: "
                              "verify the filament path engaged. [HARDWARE-PENDING]"
                              % (st["raw"] if st else "no-resp", ext, probe))
            logging.warning("box(open): BOX_EXTRUDER_EXTRUDE feeding %.1f mm (shortened) into an "
                            "UNCONFIRMED slot (addr 0x%02x ch 0x%02x, state=%s)",
                            probe, a, ch, st["raw"] if st else "no-resp")
            ext = probe
        gcmd.respond_info("BOX_EXTRUDER_EXTRUDE: wait %dC then E%.1f F%.0f%s [HARDWARE-PENDING]"
                          % (int(ext_t), ext, ext_v, "" if loaded else " (probe)"))
        # Reach temp first (blocking, in macro context this is fine).
        self.gcode.run_script_from_command("M109 S%d" % int(ext_t))
        self.gcode.run_script_from_command("M83")
        self.gcode.run_script_from_command("G1 E%.3f F%.0f" % (ext, ext_v))

    def cmd_BOX_MATERIAL_CHANGE_FLUSH(self, gcmd):
        """BOX_MATERIAL_CHANGE_FLUSH / FLUSH: repeated extrude at the purge position with
        measuring_wheel tracking (host-timed). FLUSH has NO dedicated box func -- it is a run
        of 0x10 EXTRUDE frames (decode finding). The macro passes LEN / VELOCITY / TEMP.

        SAFETY: like EXTRUDER_EXTRUDE, refuse to flush below temp. The purge length defaults to
        the [box]/[filament_rack] clean-length config; a huge LEN would over-purge -- bounded by
        box_need_clean_length_max if present."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        length = gcmd.get_float("LEN", self._pf("box_need_clean_length", 60.0), above=0.)
        velocity = gcmd.get_float("VELOCITY", self._pf("Tn_extrude_velocity", 360.0), above=0.)
        temp = gcmd.get_float("TEMP", self._pf("Tn_extrude_temp", 220.0), above=0.)
        # MELT FLOOR (MAJOR-2): above=0. is NOT enough -- TEMP=5 would M109 S5 then G1 E (cold
        # grind). Raise rather than purge below the cold-extrude floor.
        if temp < MIN_EXTRUDE_TEMP:
            raise gcmd.error(
                "BOX_MATERIAL_CHANGE_FLUSH aborted: flush temp %.0fC below MIN_EXTRUDE_TEMP "
                "(%dC). Refusing to cold-extrude (strips gears / clogs)." % (temp, MIN_EXTRUDE_TEMP))
        max_len = self._pf("box_need_clean_length_max")
        if max_len is not None and length > max_len:
            gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH: LEN %.1f > box_need_clean_length_max %.1f "
                              "-- clamping to max." % (length, max_len))
            length = max_len
        gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH ch=0x%02x len=%.1f v=%.0f temp=%.0f "
                          "[HARDWARE-PENDING -- watch purge]" % (ch, length, velocity, temp))
        self.gcode.run_script_from_command("M109 S%d" % int(temp))
        w0 = self.action.measuring_wheel(a)
        # Purge as a single extruder feed of `length` (the host-timed flush). The wire shows a
        # run of 0x10 EXTRUDE frames during this; we also nudge the box load-ramp so the slot
        # keeps feeding behind the extruder.
        self.action.extrude_load_ramp(a, ch)
        self.gcode.run_script_from_command("M83")
        self.gcode.run_script_from_command("G1 E%.3f F%.0f" % (length, velocity))
        w1 = self.action.measuring_wheel(a)
        gcmd.respond_info("BOX_MATERIAL_CHANGE_FLUSH: wheel %s -> %s" % (w0, w1))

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

    # ================= ERROR / JAM / RETRY =================
    # Jam = get_box_state stays 0x1a1f (feeding, not advancing to 0x1a20 loaded) AND
    # get_buffer_state empty after a feed. On the wire a RETRY = re-issue 0x0f motor-engage +
    # 0x11 RETRUDE feed, then re-poll 0x0a/0x0c. All tolerant of a silent CFS (no crash).

    def _is_jammed(self, addr, channel):
        """True if the slot looks jammed: state word still FEEDING (0x1a1f, not LOADED 0x1a20)
        AND the buffer node reads empty. None reads are treated as 'unknown' -> not a hard jam
        (we don't want a silent CFS to false-trigger a jam)."""
        st = self.action.get_box_state(addr)
        buf = self.action.get_buffer_state(self.action.buffer_node_addr(channel))
        feeding = bool(st and st.get("feeding"))
        empty = bool(buf and buf.get("empty"))
        return feeding and empty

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
        """Re-run the feed (0x0f engage already done by caller) + 0x11 RETRUDE feed on the buffer
        node, then re-poll 0x0a state / 0x0c buffer. Stops when the slot reads LOADED (not feeding)
        or after max_retries. SAFETY: bounded loop, never infinite; a silent CFS just exhausts the
        bound and reports 'unconfirmed' rather than hanging."""
        buf_addr = self.action.buffer_node_addr(channel)
        for attempt in range(1, max_retries + 1):
            # On the wire the feed retry is a RETRUDE to the buffer node (0x81+): 11 01 then 11 02.
            self.action.retrude(buf_addr, channel, [0x01])
            self._wait_ready(addr, 0x00, tries=20)
            self.action.retrude(buf_addr, channel, [0x02])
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
        Tolerant of a silent CFS."""
        a = self._addr(gcmd)
        ch = self._channel_from_gcmd(gcmd)
        if self._is_jammed(a, ch):
            gcmd.respond_info("BOX_CHECK_MATERIAL_REFILL 0x%02x ch=0x%02x: feed stalled -> retry"
                              % (a, ch))
            self.action.ctrl_motor(a, True)
            self._retry_feed(gcmd, a, ch)
        else:
            st = self.action.get_box_state(a)
            gcmd.respond_info("BOX_CHECK_MATERIAL_REFILL 0x%02x ch=0x%02x: state=%s (no refill needed)"
                              % (a, ch, st["raw"] if st else "no-resp"))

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
        return {"online": {("box%d" % a): (v["raw"] if v else "?") for a, v in self.online.items()},
                "box_count": self.box_count,
                "current_channel": self._cur_channel}


def load_config(config):
    return MultiColorMeterialBoxWrapper(config)
