# steer.py — GPL-3.0 replacement for steer_wrapper.cpython-39.so
#
# Version: 1.1 — 2026-06-06
#   [M4] Heartbeat hang fix: GET_STATE (0x0A) poll timeout cut from 3600 s to
#   2 s, and the heartbeat now counts consecutive misses and backs off (one
#   warning, disable) after `heartbeat_max_misses` (default 3) instead of
#   parking the greenlet on a wedged or absent bus. Re-arms on the next
#   successful steer command. See _heartbeat_loop and CMD_TIMEOUTS.
# Version: 1.0 — 2026-05-28
#
# Copyright (C) 2026  gitStoneLabs
# SPDX-License-Identifier: GPL-3.0-or-later
#
# This is a from-scratch GPL-3.0 implementation of the SteerWrapper module
# that Creality ships as a closed-source Cython binary in
# `/usr/share/klipper/klippy/extras/steer_wrapper.cpython-39.so` on Hi / K1 /
# K1C / K2 firmware. Creality has refused to publish the corresponding source
# code under GPL-3.0 Section 6 despite repeated formal requests (ongoing
# ticket #20260518752975).
#
# This implementation is derived from / cross-checked against an unencrypted
# Python source file (`steer_wrapper.py`, 239 lines) that ships alongside the
# .so on the device's filesystem. That file was a partial helper used by the
# compiled module; we have reorganized, cleaned, documented, and bug-fixed
# the logic here.
#
# Behaviour-equivalent bug fixes vs. the source-on-device:
# - `disable_heart_process()` was setting `enable=1` (matching enable_heart_process)
#   — fixed to clear the flag.
# - `is_shutdown` was used before assignment in `_handle_shutdown` — now
#   initialized in `__init__`.
# - Original retried on `LENGTH_ERR` but no such key was in the state dict;
#   we extend the state table to include LENGTH_ERR so retries actually work.
# - Heart-process retry counter was reset to `max_time` (a name collision) —
#   renamed clearly and the logic now actually counts down to disconnect.
#
# Architecture
# ============
# The "steer" mechanism is the disc/wheel inside Creality's multi-color CFS
# stack that physically selects which of N boxes feeds the toolhead. It
# speaks to a small MCU on the steer assembly over the same RS-485 bus as
# `creality_cfs.py`, using the protocol below.
#
# Protocol (frame format on RS-485):
#   byte 0: HEAD             — frame sync byte
#   byte 1: ADDR             — target address (steer default = 0x41)
#   byte 2: LEN              — payload length
#   byte 3: STATE            — status code (we send 0xFF as "request")
#   byte 4: CMD              — command opcode
#   byte 5..: DATA           — variable payload
#
# NOTE on framing: serial_485 owns the HEAD sync byte and the trailing CRC8
# on TRANSMIT (we hand it the head-less, crc-less payload starting at ADDR).
# On RECEIVE, serial_485._dispatch returns the WHOLE frame INCLUDING the HEAD
# byte: [HEAD, ADDR, LEN, STATE, CMD, *DATA, CRC]. The *_POS offsets below
# therefore index that HEAD-inclusive received frame (HEAD=0, ADDR=1, LEN=2,
# STATE=3...) — STATE_POS=3 is correct as-is. Do NOT "fix" the offsets by
# subtracting one for a stripped HEAD; the HEAD is present in the response.
#
# Commands:
#   0x01 CREATE_CONNECT     — initial handshake to bring the steer online
#   0x0A GET_STATE          — poll for status; used in 5-second heartbeat
#   0x56 CPU_RESET          — force a reboot of the steer MCU
#   0x80 GET_CAMERA_MODULE  — query the optional CFS camera module info
#
# G-code surface registered with Klipper:
#   STEER_CREATE_CONNECT    [ADDR=<int>]
#   STEER_GET_STATE         [ADDR=<int>]
#   STEER_CPU_RESET         [ADDR=<int>]
#   STEER_CAMERA_MODULE     [ADDR=<int>]
#
# Dependencies:
#   - `[serial_485 serial485]` Klipper module providing
#     `cmd_send_data_with_response(data, timeout) -> bytes | None`
#     This is the RS-485 transport that creality_cfs.py uses too.
#     Without this module the SteerWrapper logs a warning and runs idle.
#
# Install:
#   cp steer.py ~/klipper/klippy/extras/steer.py
#   # Move the closed-source .so out of the way:
#   mv ~/klipper/klippy/extras/steer_wrapper.cpython-39.so \
#      ~/klipper/klippy/extras/steer_wrapper.cpython-39.so.ORIG
#
# Config example:
#   [steer]
#   default_addr: 0x41
#   heartbeat_interval: 5.0
#   max_timeouts_before_disconnect: 5
#   heartbeat_max_misses: 3
#
# See: https://github.com/gitstonelabs/

import logging

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

# Frame field offsets into the HEAD-INCLUSIVE frame that serial_485 returns on
# receive (NOT a HEAD-stripped frame). serial_485._dispatch delivers the whole
# frame [HEAD, ADDR, LEN, STATE, CMD, *DATA, CRC], so HEAD is at index 0 and the
# STATE byte we read is at index 3. STATE_POS=3 is correct against that frame.
HEAD_POS = 0
ADDR_POS = 1
LEN_POS = 2
STATE_POS = 3
CMD_POS = 4
DATA_POS = 5

# Box command opcodes (single bytes on the wire).
BOX_CMD_CREATE_CONNECT = b"\x01"
BOX_CMD_GET_STATE = b"\x0A"
BOX_CMD_CPU_RESET = b"\x56"
BOX_CMD_GET_CAMERA_MODULE = b"\x80"

# Status codes returned by the steer MCU in the STATE byte.
STATE_OK = 0x00
STATE_PARAMS_ERR = 0x01
STATE_CRC_ERR = 0x02
STATE_STATE_ERR = 0x03
STATE_LENGTH_ERR = 0x04  # extended: original lacked this key, see header

STATE_NAMES = {
    STATE_OK: "OK",
    STATE_PARAMS_ERR: "PARAMS_ERR",
    STATE_CRC_ERR: "CRC_ERR",
    STATE_STATE_ERR: "STATE_ERR",
    STATE_LENGTH_ERR: "LENGTH_ERR",
}

# Default RS-485 address for the steer MCU (per Creality firmware).
DEFAULT_STEER_ADDR = 0x41

# Per-command timeouts (seconds).
TIMEOUT_SHORT = 2
TIMEOUT_LONG = 150
TIMEOUT_LONGER = 300
TIMEOUT_MAX = 3600

CMD_TIMEOUTS = {
    "CREATE_CONNECT": TIMEOUT_SHORT,
    # [M4 2026-06-06 gitStoneLabs] GET_STATE is the heartbeat poll (opcode 0x0A).
    # It was TIMEOUT_MAX (3600 s): on a wedged or absent bus a single poll
    # parked the heartbeat greenlet for up to an hour. A heartbeat must fail
    # fast, so it now uses TIMEOUT_SHORT (2 s) and relies on the consecutive-
    # miss back-off in SteerWrapper._heartbeat_loop instead of a long block.
    # Revert: set this back to TIMEOUT_MAX to restore the original 1-hour park.
    "GET_STATE": TIMEOUT_SHORT,
    "CPU_RESET": TIMEOUT_SHORT,
    "GET_CAMERA_MODULE": TIMEOUT_SHORT,
    "SET_BOX_MODE": TIMEOUT_SHORT,
}

# [M4] Consecutive heartbeat misses tolerated before we stop hammering the bus.
# After this many back-to-back GET_STATE timeouts the heartbeat logs one
# warning and disables itself (it can be re-armed by a successful command).
DEFAULT_HEARTBEAT_MAX_MISSES = 3

# Number of transmit retries on CRC/length errors before giving up.
TRANSMIT_RETRY_COUNT = 5


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _b(value):
    """Convert a single int (0..255) to a 1-byte bytes object."""
    return bytes([value])


def _hex_bytes(data):
    """Format a bytes object as a readable space-separated hex string for logging."""
    if data is None:
        return "<none>"
    return " ".join("0x%02x" % b for b in data)


# ---------------------------------------------------------------------------
# State + service classes
# ---------------------------------------------------------------------------

class _SteerState:
    """Connection + enable state shared between the wrapper and the service."""

    __slots__ = ("connected", "enabled", "is_shutdown")

    def __init__(self):
        self.connected = False
        self.enabled = False
        self.is_shutdown = False


class _SteerService:
    """RS-485 communication and heartbeat logic for the steer MCU.

    Wraps the printer's `[serial_485 serial485]` object and provides
    high-level command methods for each opcode. Tracks connection state
    via the shared _SteerState reference.
    """

    def __init__(self, config, state):
        self.config = config
        self.state = state

        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")

        # These are bound at klippy:ready when other modules exist.
        self.toolhead = None
        self.serial_485 = None
        self.print_stats = None

        self.printer.register_event_handler(
            "klippy:shutdown", self._handle_shutdown
        )
        self.printer.register_event_handler(
            "klippy:ready", self._handle_ready
        )

    # --- lifecycle ------------------------------------------------------

    def enable_heartbeat(self):
        """Turn on the 5-second polling heartbeat."""
        self.state.enabled = True

    def disable_heartbeat(self):
        """Turn off the polling heartbeat. (Bug-fix vs. upstream.)"""
        self.state.enabled = False

    def _handle_shutdown(self):
        self.state.is_shutdown = True

    def _handle_ready(self):
        self.state.is_shutdown = False
        self._bind_dependencies()

    def _bind_dependencies(self):
        """Look up dependent Klipper objects after klippy:ready fires."""
        self.toolhead = self.printer.lookup_object("toolhead", default=None)
        # serial_485 module name as registered by creality_cfs / serial_485 package
        self.serial_485 = self.printer.lookup_object(
            "serial_485 serial485", default=None
        )
        if self.serial_485 is None:
            logger.warning(
                "steer: [serial_485 serial485] not configured — steer "
                "will run idle. Add the serial_485 module to printer.cfg "
                "if you actually have a Creality steer mechanism."
            )
        self.print_stats = self.printer.lookup_object(
            "print_stats", default=None
        )

    # --- timeout handling ----------------------------------------------

    def _handle_timeout(self, addr_int):
        """Mark steer as disconnected on persistent timeout."""
        if self.state.connected:
            if self.state.enabled:
                logger.warning(
                    "steer: serial_485 communication timeout, addr=0x%02x",
                    addr_int,
                )
            self.state.connected = False

    # --- low-level send/recv -------------------------------------------

    def _send_data(self, addr_bytes, cmd, timeout, state_byte=b"\xff",
                   data=b"", report_err=True):
        """Build a frame, send via serial_485, parse the response state.

        Returns True on OK reply, False on definite error, None on timeout
        when polling GET_STATE.
        """
        if self.serial_485 is None:
            return False

        payload_len = 1 + len(cmd) + len(data) + 1
        frame = addr_bytes + _b(payload_len) + state_byte + cmd + data
        logger.debug("steer >>> %s (timeout=%s)", _hex_bytes(frame), timeout)

        # Polling commands (GET_STATE) don't retry — they're heartbeats.
        # [M4 2026-06-06] Key this off the GET_STATE opcode, not the timeout
        # value: GET_STATE no longer carries the TIMEOUT_MAX sentinel (it now
        # uses TIMEOUT_SHORT), so the old `timeout >= TIMEOUT_MAX` test would
        # have wrongly enabled retries on the heartbeat. The heartbeat stays
        # single-shot; back-off is handled by the caller's miss counter.
        retries_left = (
            0 if cmd == BOX_CMD_GET_STATE else TRANSMIT_RETRY_COUNT
        )

        while True:
            response = self.serial_485.cmd_send_data_with_response(
                frame, timeout
            )

            if response is None:
                # Timeout. For the heartbeat we just return None and let
                # the caller count it; for other commands we transition
                # to disconnected.
                if cmd == BOX_CMD_GET_STATE:
                    return None
                self._handle_timeout(
                    int.from_bytes(addr_bytes, byteorder="big")
                )
                return False

            logger.debug("steer <<< %s", _hex_bytes(response))

            if len(response) <= STATE_POS:
                logger.warning(
                    "steer: truncated response (%d bytes) — ignoring",
                    len(response),
                )
                if retries_left <= 0:
                    return False
                retries_left -= 1
                continue

            ret_state = response[STATE_POS]
            ret_name = STATE_NAMES.get(ret_state, "UNKNOWN(0x%02x)" % ret_state)
            logger.debug("steer:   state=%s", ret_name)

            if ret_state == STATE_OK:
                return True
            if ret_state == STATE_PARAMS_ERR:
                logger.error("steer: params error from MCU — %s",
                             _hex_bytes(frame))
                return False
            if ret_state in (STATE_CRC_ERR, STATE_LENGTH_ERR):
                if retries_left <= 0:
                    logger.warning("steer: out of retries on %s", ret_name)
                    return False
                retries_left -= 1
                continue
            # STATE_ERR or anything else
            logger.warning("steer: MCU reported state %s — treating as fail",
                           ret_name)
            return False

    # --- command wrappers ----------------------------------------------

    def create_connect(self, addr_int):
        return self._send_data(
            _b(addr_int), BOX_CMD_CREATE_CONNECT,
            CMD_TIMEOUTS["CREATE_CONNECT"]
        )

    def get_state(self, addr_int):
        return self._send_data(
            _b(addr_int), BOX_CMD_GET_STATE,
            CMD_TIMEOUTS["GET_STATE"]
        )

    def cpu_reset(self, addr_int):
        return self._send_data(
            _b(addr_int), BOX_CMD_CPU_RESET,
            CMD_TIMEOUTS["CPU_RESET"]
        )

    def get_camera_module(self, addr_int):
        return self._send_data(
            _b(addr_int), BOX_CMD_GET_CAMERA_MODULE,
            CMD_TIMEOUTS["GET_CAMERA_MODULE"]
        )


# ---------------------------------------------------------------------------
# Klipper-facing module class
# ---------------------------------------------------------------------------

class SteerWrapper:
    """Main steer module — registers G-code commands and runs the heartbeat."""

    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")

        # Configurable parameters
        self.default_addr = config.getint(
            "default_addr", DEFAULT_STEER_ADDR, minval=1, maxval=255
        )
        self.heartbeat_interval = config.getfloat(
            "heartbeat_interval", 5.0, above=0.5
        )
        self.max_timeouts_before_disconnect = config.getint(
            "max_timeouts_before_disconnect", 5, minval=1
        )
        # [M4] After this many CONSECUTIVE heartbeat misses, stop polling a
        # wedged/absent bus: log one warning and disable the heartbeat.
        self.heartbeat_max_misses = config.getint(
            "heartbeat_max_misses", DEFAULT_HEARTBEAT_MAX_MISSES, minval=1
        )

        self.state = _SteerState()
        self.service = _SteerService(config, self.state)

        # G-code commands
        self.gcode.register_command(
            "STEER_CREATE_CONNECT", self.cmd_create_connect,
            desc="Send CREATE_CONNECT to the steer MCU."
        )
        self.gcode.register_command(
            "STEER_GET_STATE", self.cmd_get_state,
            desc="Poll the steer MCU for current state."
        )
        self.gcode.register_command(
            "STEER_CPU_RESET", self.cmd_cpu_reset,
            desc="Force a reboot of the steer MCU."
        )
        self.gcode.register_command(
            "STEER_CAMERA_MODULE", self.cmd_camera_module,
            desc="Query the optional CFS camera module."
        )

        self.printer.register_event_handler(
            "klippy:ready", self._on_ready
        )

    # --- klippy:ready / heartbeat -------------------------------------

    def _on_ready(self):
        self._arm_heartbeat()

    def _arm_heartbeat(self):
        """[M4] (Re)start the heartbeat callback if it is not already running.

        Idempotent: enabling an already-enabled heartbeat is a no-op (the
        existing _heartbeat_loop is still scheduled). When the heartbeat was
        previously disabled by the consecutive-miss back-off, this re-enables
        it and registers a fresh callback so a recovered bus resumes polling.
        """
        if self.state.enabled:
            return
        self.service.enable_heartbeat()
        self.reactor.register_callback(self._heartbeat_loop)

    def _heartbeat_loop(self, eventtime):
        """Reactor callback: poll steer state every heartbeat_interval seconds.

        [M4 2026-06-06 gitStoneLabs] Heartbeat hang fix.

        Each GET_STATE poll now uses a short (2 s) transport timeout instead of
        the old 3600 s one, so a wedged or absent bus can no longer park this
        greenlet for up to an hour. We count CONSECUTIVE misses and, after
        `heartbeat_max_misses` (default 3), stop hammering the bus: we log one
        warning, mark steer disconnected, disable the heartbeat, and return
        reactor.NEVER so this callback is not rescheduled. The heartbeat is
        re-armed (via `_on_ready` / `enable_heartbeat`) the next time a steer
        command is issued and succeeds, so a transient bus stall self-heals.

        Revert: restore the previous unbounded loop and set
        CMD_TIMEOUTS["GET_STATE"] back to TIMEOUT_MAX.
        """
        consecutive_misses = 0

        while True:
            if self.printer.is_shutdown():
                return self.reactor.NEVER
            if not self.state.enabled:
                # Heartbeat was disabled (e.g. by a prior back-off). Stop the
                # callback rather than spinning the reactor.
                return self.reactor.NEVER

            response = self.service.get_state(self.default_addr)
            if response is None:
                consecutive_misses += 1
                if consecutive_misses >= self.heartbeat_max_misses:
                    # Back off: one warning, mark disconnected, stop polling.
                    self.service._handle_timeout(self.default_addr)
                    logger.warning(
                        "steer: %d consecutive heartbeat misses on a wedged or "
                        "absent bus (addr=0x%02x) — disabling heartbeat to stop "
                        "hammering the bus. Re-arms on the next successful steer "
                        "command.",
                        consecutive_misses, self.default_addr,
                    )
                    self.service.disable_heartbeat()
                    return self.reactor.NEVER
            else:
                consecutive_misses = 0
                if not self.state.connected:
                    self.state.connected = True
                    logger.info(
                        "steer: connected to MCU at addr=0x%02x",
                        self.default_addr
                    )

            self.reactor.pause(
                self.reactor.monotonic() + self.heartbeat_interval
            )

    # --- G-code handlers ----------------------------------------------

    def _addr_from_gcmd(self, gcmd):
        addr = gcmd.get_int("ADDR", 0, minval=0, maxval=255)
        if addr == 0:
            addr = self.default_addr
        return addr

    def cmd_create_connect(self, gcmd):
        addr = self._addr_from_gcmd(gcmd)
        if not self.state.connected:
            gcmd.respond_info("Steer not connected (heartbeat hasn't seen it)")
            # Fall through anyway — explicit user request should attempt it
        ok = self.service.create_connect(addr)
        if ok:
            # [M4] Bus is alive again — re-arm the heartbeat if it backed off.
            self._arm_heartbeat()
        gcmd.respond_info(
            "STEER_CREATE_CONNECT addr=0x%02x -> %s" % (addr, "OK" if ok else "FAIL")
        )

    def cmd_get_state(self, gcmd):
        addr = self._addr_from_gcmd(gcmd)
        result = self.service.get_state(addr)
        if result is None:
            gcmd.respond_info("STEER_GET_STATE addr=0x%02x -> TIMEOUT" % addr)
        else:
            if result:
                # [M4] Bus answered — re-arm the heartbeat if it backed off.
                self._arm_heartbeat()
            gcmd.respond_info(
                "STEER_GET_STATE addr=0x%02x -> %s" % (addr, "OK" if result else "FAIL")
            )

    def cmd_cpu_reset(self, gcmd):
        addr = self._addr_from_gcmd(gcmd)
        if not self.state.connected:
            gcmd.respond_info("Steer not connected — CPU reset will likely time out")
        ok = self.service.cpu_reset(addr)
        gcmd.respond_info(
            "STEER_CPU_RESET addr=0x%02x -> %s" % (addr, "OK" if ok else "FAIL")
        )

    def cmd_camera_module(self, gcmd):
        addr = self._addr_from_gcmd(gcmd)
        if not self.state.connected:
            gcmd.respond_info("Steer not connected — camera query will likely time out")
        ok = self.service.get_camera_module(addr)
        gcmd.respond_info(
            "STEER_CAMERA_MODULE addr=0x%02x -> %s" % (addr, "OK" if ok else "FAIL")
        )

    # --- public status API --------------------------------------------

    def get_status(self, eventtime=None):
        # [2026-06-06 gitStoneLabs] Contract-fidelity fix: the closed-source
        # steer_wrapper returned exactly {'state': connected, 'enable': enable}
        # (confirmed in steer_wrapper.cython-api.md §4/§2.3). A Moonraker panel
        # or macro reading `printer.steer.state` / `.enable` breaks if those
        # keys are absent. Restore the original keys and KEEP the descriptive
        # ones as extras so both old and new consumers work.
        # Revert: drop the 'state'/'enable' entries to return only the new keys.
        return {
            "state": self.state.connected,       # contract key (binary-faithful)
            "enable": self.state.enabled,        # contract key (binary-faithful)
            "connected": self.state.connected,   # extra: descriptive alias
            "enabled": self.state.enabled,       # extra: descriptive alias
            "default_addr": self.default_addr,
            "heartbeat_interval": self.heartbeat_interval,
        }


# ---------------------------------------------------------------------------
# Klipper module load entry point
# ---------------------------------------------------------------------------

def load_config(config):
    """Entry point — Klipper calls this when `[steer]` is in printer.cfg."""
    return SteerWrapper(config)
