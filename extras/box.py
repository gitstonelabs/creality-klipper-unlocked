# box.py
# Open reimplementation of Creality's box_wrapper.cpython-39.so (MultiColorMeterialBoxWrapper)
# = the CFS (Creality Filament System) multi-color material-box manager on the Creality Hi.
#
# *** Status: DEPLOYABLE SCAFFOLD ***
# The CFS box RS485 protocol is ~70% decoded (see captures/cfs-re/CFS_SO_STATUS.md and the mature
# repos/creality-cfs-klipper/src/creality_cfs.py). This module provides:
#   - the RS485 box command layer through the Hi's shared `serial_485` transport (NOT pyserial --
#     on the Hi the bus is owned by [serial_485 serial485] on /dev/ttyS5),
#   - the 7 CONFIRMED commands (set_box_mode/get_box_state/set_pre_loading/get_version_sn/
#     extrude_process/retrude_process/version_info) wired live,
#   - stubs (logged no-ops) for the ~10 commands whose func codes still need a live CFS capture,
#   - registration of the BOX_* gcode tokens the stock .so owned, so box.cfg loads with no
#     "unknown command" errors -- and SKIPPING any token a box.cfg [gcode_macro] already owns
#     (defensive _register, below), so this scaffold never collides with the operator's macros,
#   - graceful tolerance of a missing/silent CFS (no crash, like the open motor_control).
# What it does NOT yet do: the full filament-change CHOREOGRAPHY (cut->retract->extrude->flush->
# clean) -- those BOX_* primitives are registered as stubs; that orchestration is the large port.
#
# Frame contract (serial_485 prepends 0xF7 + appends CRC-8 poly 0x07): caller passes
# bytes([addr, len, status, func, *data]) where len = len(data)+3.  CFS uses status 0xFF for
# operational commands, 0x00 for addressing. Boxes are addressed 0x01-0x04.
#
# SPDX-License-Identifier: GPL-3.0-or-later ; gitStoneLabs

import logging

STATUS_OPERATIONAL = 0xFF
STATUS_ADDRESSING  = 0x00

# --- CONFIRMED box RS485 command codes (decoded from live capture in creality_cfs.py) ---
CMD_CREATE_CONNECT  = 0x01   # inferred (steer/external_material use 0x01/0x02 for connect)
CMD_SET_BOX_MODE    = 0x04
CMD_GET_BOX_STATE   = 0x08
CMD_SET_PRE_LOADING = 0x0D
CMD_GET_VERSION_SN  = 0x14
CMD_EXTRUDE_PROCESS = 0x10
CMD_RETRUDE_PROCESS = 0x11
CMD_VERSION_INFO    = 0xF0
# --- func codes still needing a live CFS capture -> None so we never send a bogus frame ---
CMD_COMMUNICATION_TEST          = None
CMD_GET_BUFFER_STATE            = None
CMD_GET_FILAMENT_SENSOR_STATE   = None
CMD_GET_HARDWARE_STATUS         = None
CMD_GET_RFID                    = None
CMD_GET_REMAIN_LEN              = None
CMD_MEASURING_WHEEL             = None
CMD_CTRL_CONNECTION_MOTOR_ACTION = None
CMD_EXTRUDE2_PROCESS            = None
CMD_TIGHTEN_UP_ENABLE           = None

# Box state byte (confirmed from capture)
BOX_STATES = {0x0F: "IDLE", 0x00: "BUSY", 0x02: "ACTIVE"}

# 0x10 EXTRUDE_PROCESS sub-commands + motor-state bytes (confirmed)
EXTRUDE_SUB_INIT, EXTRUDE_SUB_POLL, EXTRUDE_SUB_STREAM = 0x00, 0x04, 0x05
EXTRUDE_STATE_ACCEL, EXTRUDE_STATE_SPEED = 0xC3, 0xC4
EXTRUDE_POLL_MAX = 8

ADDR_BOX_MIN, ADDR_BOX_MAX = 0x01, 0x04


class BoxAction:
    """RS485 protocol layer to the CFS boxes (addr 0x01-0x04) via the shared serial_485 transport."""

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

    # ---- confirmed commands ----
    def create_connect(self, addr):
        return self._send(addr, CMD_CREATE_CONNECT, timeout=2.0) is not None

    def get_box_state(self, addr, param=0x00):
        resp = self._send(addr, CMD_GET_BOX_STATE, [param])
        if not resp or len(resp) < 6:
            return None
        state = resp[5] if len(resp) > 6 else resp[-1]   # state byte (last data byte)
        return {"state": state, "name": BOX_STATES.get(state, "0x%02X" % state)}

    def get_version_sn(self, addr):
        resp = self._send(addr, CMD_GET_VERSION_SN)
        if not resp or len(resp) < 6:
            return None
        return bytes(resp[5:-1]).rstrip(b"\x00").decode("ascii", "replace")

    def version_info(self, addr):
        resp = self._send(addr, CMD_VERSION_INFO, [0x00])
        if not resp or len(resp) < 6:
            return None
        return bytes(resp[5:-1]).rstrip(b"\x00").decode("ascii", "replace")

    def set_box_mode(self, addr, mode, param=0x01):
        resp = self._send(addr, CMD_SET_BOX_MODE, [mode, param])
        return resp is not None

    def set_pre_loading(self, addr, slot_mask, enable):
        resp = self._send(addr, CMD_SET_PRE_LOADING, [slot_mask, enable])
        return resp is not None

    def extrude_process(self, addr):
        """0x10: INIT(0x02 0x00) -> POLL(0x02 0x04) -> STREAM(0x02 0x05) xN; pos = uint16 @0.01mm."""
        out = {"init_ok": False, "final_pos": 0.0, "final_state": 0x00, "polls": 0}
        resp = self._send(addr, CMD_EXTRUDE_PROCESS, [0x02, EXTRUDE_SUB_INIT, 0x00], timeout=0.5)
        if resp is None:
            return out
        out["init_ok"] = (len(resp) > 5 and resp[5] == 0x00)
        self._send(addr, CMD_EXTRUDE_PROCESS, [0x02, EXTRUDE_SUB_POLL, 0x00], timeout=0.5)
        for _ in range(EXTRUDE_POLL_MAX):
            r = self._send(addr, CMD_EXTRUDE_PROCESS, [0x02, EXTRUDE_SUB_STREAM, 0x00], timeout=0.5)
            d = bytes(r[5:-1]) if r and len(r) >= 7 else b""
            if len(d) >= 3:
                out["final_state"] = d[0]
                out["final_pos"] = ((d[1] << 8) | d[2]) / 100.0
                out["polls"] += 1
        return out

    def retrude_process(self, addr):
        return self._send(addr, CMD_RETRUDE_PROCESS, [0x02, 0x01], timeout=0.5) is not None


# Every BOX_* gcode the stock .so registers / box.cfg macros call. Real handlers are attached for
# the RS485-decoded ones; the rest get a logged no-op so box.cfg never hits "unknown command".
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
    # raised "Unknown command" and ABORTED the print (worse than a load error). Registered here
    # as logged no-op stubs (via _make_stub) -- surface parity only; the cut->retract->extrude->
    # flush->clean choreography is still SCOPED FUTURE WORK (creality_cfs.py is the real path).
    # BOX_SET_TEMP is intentionally NOT re-listed: it is already registered above (line ~152);
    # re-adding it would make gcode.register_command raise "already registered".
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
        # the values are available when the cut->retract->extrude->flush choreography
        # is ported. These are user-supplied config strings, NOT protocol bytes and
        # NOT any fragment copied from Creality's box_wrapper.so -- the [box] option
        # NAMES come from the stock box.cfg config surface, the VALUES are whatever
        # the user set. ("verbatim" previously here only meant "copied through
        # unparsed"; reworded to remove any implication of copied source.)
        self.params = {}
        for opt in config.get_prefix_options(""):
            try:
                self.params[opt] = config.get(opt)
            except Exception:
                pass
        bus_name = config.get("bus", "serial485")
        self.box_count = config.getint("box_count", 4, minval=1, maxval=4)
        self.action = BoxAction(self.printer, bus_name)
        self.online = {}           # addr -> last get_box_state result

        explicit = {
            "BOX_CREATE_CONNECT": self.cmd_BOX_CREATE_CONNECT,
            "BOX_GET_BOX_STATE": self.cmd_BOX_GET_BOX_STATE,
            "BOX_GET_VERSION_SN": self.cmd_BOX_GET_VERSION_SN,
            "BOX_SET_BOX_MODE": self.cmd_BOX_SET_BOX_MODE,
            "BOX_SET_PRE_LOADING": self.cmd_BOX_SET_PRE_LOADING,
            "BOX_EXTRUDE_PROCESS": self.cmd_BOX_EXTRUDE_PROCESS,
            "BOX_RETRUDE_PROCESS": self.cmd_BOX_RETRUDE_PROCESS,
            "BOX_EXTRUDE_MATERIAL": self.cmd_BOX_EXTRUDE_PROCESS,
            "BOX_RETRUDE_MATERIAL": self.cmd_BOX_RETRUDE_PROCESS,
        }
        self._skipped = []
        for name in BOX_GCODES:
            handler = explicit.get(name, self._make_stub(name))
            self._register(name, handler)

        # contract-diff #2 fix (2026-06-06): the stock .so registers BARE aliases (no BOX_
        # prefix) ALONGSIDE the BOX_-prefixed tokens. Some stock macros call the bare form
        # (e.g. `SET_BOX_MODE MODE=1`); without these, that line raises "Unknown command"
        # MID-JOB and aborts the print. Each bare alias points at the SAME handler as its
        # prefixed form: the live handlers for SET_BOX_MODE/GET_VERSION_SN, the no-op stub
        # for CUT_POS_DETECT (whose prefixed form BOX_CUT_POS_DETECT is itself a stub here).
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
        # that dispatches AFTER ready, outside assert_no_pause -- same shape as
        # creality_cfs._handle_ready / steer._on_ready. Register only here; no
        # bus I/O. Revert: move the loop from _deferred_probe back into this
        # method and drop the register_callback line.
        self.reactor.register_callback(self._deferred_probe)

    def _deferred_probe(self, eventtime):
        # Runs as a reactor callback (post-ready, no assert_no_pause), so the
        # blocking get_box_state reads are legal here. Probe boxes once and
        # tolerate a missing/silent CFS (no crash).
        found = 0
        for addr in range(ADDR_BOX_MIN, self.box_count + 1):
            st = self.action.get_box_state(addr)
            if st is not None:
                self.online[addr] = st
                found += 1
                logging.info("box(open): box 0x%02x online, state=%s", addr, st["name"])
        self.gcode.respond_info("box(open): %d CFS box(es) online" % found if found
                                else "box(open): no CFS boxes responding (bus idle)")
        return self.reactor.NEVER

    # ---- explicit (RS485-decoded) handlers ----
    def _addr(self, gcmd):
        return gcmd.get_int("ADDR", gcmd.get_int("NUM", 1), minval=ADDR_BOX_MIN, maxval=ADDR_BOX_MAX)

    def cmd_BOX_CREATE_CONNECT(self, gcmd):
        a = self._addr(gcmd)
        gcmd.respond_info("BOX_CREATE_CONNECT 0x%02x -> %s" % (a, "ok" if self.action.create_connect(a) else "no-resp"))

    def cmd_BOX_GET_BOX_STATE(self, gcmd):
        a = self._addr(gcmd)
        st = self.action.get_box_state(a)
        gcmd.respond_info("BOX_GET_BOX_STATE 0x%02x -> %s" % (a, st["name"] if st else "NO RESPONSE"))

    def cmd_BOX_GET_VERSION_SN(self, gcmd):
        a = self._addr(gcmd)
        v = self.action.get_version_sn(a) or self.action.version_info(a)
        gcmd.respond_info("BOX_GET_VERSION_SN 0x%02x -> %s" % (a, v or "NO RESPONSE"))

    def cmd_BOX_SET_BOX_MODE(self, gcmd):
        a = self._addr(gcmd)
        mode = gcmd.get_int("MODE", 0, minval=0, maxval=255)
        ok = self.action.set_box_mode(a, mode, gcmd.get_int("PARAM", 1, minval=0, maxval=255))
        gcmd.respond_info("BOX_SET_BOX_MODE 0x%02x mode=0x%02x -> %s" % (a, mode, "ok" if ok else "no-resp"))

    def cmd_BOX_SET_PRE_LOADING(self, gcmd):
        a = self._addr(gcmd)
        ok = self.action.set_pre_loading(a, gcmd.get_int("MASK", 0x0F, minval=0, maxval=255),
                                         gcmd.get_int("ENABLE", 1, minval=0, maxval=1))
        gcmd.respond_info("BOX_SET_PRE_LOADING 0x%02x -> %s" % (a, "ok" if ok else "no-resp"))

    def cmd_BOX_EXTRUDE_PROCESS(self, gcmd):
        a = self._addr(gcmd)
        r = self.action.extrude_process(a)
        gcmd.respond_info("BOX_EXTRUDE 0x%02x init=%s pos=%.2fmm state=0x%02x polls=%d"
                          % (a, r["init_ok"], r["final_pos"], r["final_state"], r["polls"]))

    def cmd_BOX_RETRUDE_PROCESS(self, gcmd):
        a = self._addr(gcmd)
        gcmd.respond_info("BOX_RETRUDE 0x%02x -> %s" % (a, "ack" if self.action.retrude_process(a) else "no-resp"))

    def _register(self, name, handler):
        # Defensive registration. box.cfg defines several BOX_* tokens as
        # [gcode_macro]s (BOX_GO_TO_EXTRUDE_POS, BOX_CHECK_MATERIAL, ...) and some
        # wrap an existing command via rename_existing. If box.py registers a name
        # a macro already owns, gcode.register_command aborts klippy at load
        # ("key57 ... already registered" -- the 2026-06-06 live metal test hit
        # exactly this on BOX_GO_TO_EXTRUDE_POS). Mirror gcode.py's own collision
        # check and skip: the macro carries the real motion g-code, this token is a
        # logged no-op stub, so the macro must win. Revert: replace the body with a
        # bare self.gcode.register_command(name, handler, desc="box(open): " + name).
        ready = getattr(self.gcode, "ready_gcode_handlers", None)
        if ready is not None and name in ready:
            logging.info("box(open): %s already registered (a macro/module owns it) -- skip", name)
            self._skipped.append(name)
            return
        self.gcode.register_command(name, handler, desc="box(open): " + name)

    def _make_stub(self, name):
        def _stub(gcmd):
            logging.info("box(open): %s (stub -- choreography/func-code pending CFS capture) %s",
                         name, gcmd.get_commandline())
        return _stub

    def get_status(self, eventtime):
        return {"online": {("box%d" % a): v["name"] for a, v in self.online.items()},
                "box_count": self.box_count}


def load_config(config):
    return MultiColorMeterialBoxWrapper(config)
