# auto_addr.py — GPL-3.0 implementation of the Creality RS-485 auto-addressing
# module (originally shipped as a plain-Python file alongside the closed
# proprietary .so wrappers).
#
# Version: 1.0 — 2026-05-28
#
# Copyright (C) 2026  gitStoneLabs
# SPDX-License-Identifier: GPL-3.0-or-later
#
# This module discovers, addresses, and monitors slave devices on the
# Creality RS-485 bus shared by:
#   * MB  (Material Box) — the CFS filament boxes (1..4 daisy-chained)
#   * CLM (Closed-Loop Motor) — the S42C / similar smart-stepper drivers
#   * BTM (Belt-Tensioning Motor) — the CFS internal belt motors
#
# It handles the full protocol stack: 0xF7-headed packets with CRC-8/SMBUS
# (poly 0x07), broadcast-then-narrow auto-discovery, persistent UID table,
# online-state machine with lost-count tracking, and recovery from
# slaves that reboot into bootloader (loader → app mode push).
#
# This is a from-scratch GPL-3.0 implementation, cross-checked against
# `auto_addr_wrapper.py` (696 lines) that ships on the printer's filesystem.
# We have:
#   - Translated all Chinese comments to English
#   - Replaced the original `dprintf` debug switch with standard `logging`
#   - Fixed a variable-shadowing bug in `set_addr_table` (inner `for i`)
#   - Loosened the tight coupling to the `box` module (heart_process_enable
#     check is now optional and via a generic hook)
#   - Added type hints throughout
#   - Kept the persistent UID table format compatible with stock printers
#     so a user can swap between stock and gitStoneLabs without losing
#     their CFS auto-address state
#
# Protocol summary
# ================
# Frame format on RS-485 (wrapped by the existing serial_485 module):
#   HEAD(0xF7) SLAVE_ADDR LEN STATUS FUNCTION_CODE [DATA...] CRC8
#
# Function codes:
#   0xA0  CMD_SET_SLAVE_ADDR    — broadcast: assign an address to a slave
#   0xA1  CMD_GET_SLAVE_INFO    — broadcast: ask all slaves to identify
#   0xA2  CMD_ONLINE_CHECK      — unicast: ping a slave by address
#   0xA3  CMD_GET_ADDR_TABLE    — unicast: query the slave's current address
#   0x0B  CMD_LOADER_TO_APP     — broadcast: tell bootloader-stuck slaves to jump to app
#
# Broadcast addresses (type-filtered):
#   0xFF  BROADCAST_ADDR         — everyone
#   0xFE  BROADCAST_ADDR_MB      — material boxes only
#   0xFD  BROADCAST_ADDR_CLM     — closed-loop motors only
#   0xFC  BROADCAST_ADDR_BTM     — belt-tension motors only
#
# Status:
#   0x00  STATUS_OK
#
# Per-device-type address pools:
#   MB:  0x01..0x04 (4 boxes max)
#   CLM: 0x81..0x84 (4 closed-loop motors max)
#   BTM: 0x91..0x92 (2 belt-tension motors max)
#
# Each slave has a 12-byte UID baked into its firmware. The auto-address
# algorithm preserves the UID→address mapping in a JSON file
# (<base>/creality/userdata/auto_addr/uniids.json) so that after a power cycle
# each slave gets the SAME address it had before, where possible. This file is
# written ONLY on a genuine change — it does NOT use Klipper SAVE_CONFIG and so
# never forces a klippy restart (the round-4 SAVE_CONFIG persistence config_reset
# the linux 'rpi' MCU on every boot -> key298 boot-brick; see the JSON persistence
# block below). The legacy [auto_addr] *_addr_table_uniids config key is
# migrate-read once on first boot if the JSON is absent.
#
# Klipper G-code commands:
#   PRINT_ADDR_TABLE            Dumps the current address/UID/state table
#
# Config example:
#   [auto_addr]
#   debug: 0                            # set to 1 for verbose logging
#   enable_mb: True                     # set False if you have no CFS boxes
#   enable_clm: False                   # default OFF; CLM pool 0x81-0x84 collides with the motor_control FOC servo at 0x81. Enable only with RS485 CLM steppers and no FOC servo.
#   enable_btm: False                   # belt-tension motors default off
#
# Events emitted on the Klipper bus (for other modules to hook):
#   auto_addr:start                     — fired by motor_control during cold start
#   auto_addr:set_finished              — after initial broadcast set is done
#   auto_addr:get_finished               — after periodic address-table read

import logging
import copy
import os
import json
from dataclasses import dataclass, field
from typing import List, Optional


logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# JSON UID persistence (rpi-latch-safe — replaces SAVE_CONFIG persistence)
# ---------------------------------------------------------------------------
# DEPLOY-SAFETY FIX (2026-06-08, the key298 rpi-shutdown SAVE_CONFIG loop):
# the round-4 code persisted the MB uniid table via Klipper SAVE_CONFIG. SAVE_CONFIG
# forces a full klippy restart; that restart issues a config_reset to the linux 'rpi'
# MCU (mcu.py:1016) which an INTERNAL klippy restart does NOT recover from (it does not
# relaunch klipper_mcu), so 'rpi' stays shutdown-latched -> key298 every boot. Because
# the seed handler re-saved on EVERY boot (and a stray [cfs_bus_tap] inside the autosave
# region broke the read-back), the SAVE_CONFIG/restart self-perpetuated and bricked boot.
# FIX: persist the uniid tables to a SEPARATE JSON file (read on boot, write ONLY on a
# genuine change) — exactly the pattern box.py uses for box_state/tn_data.json. No
# SAVE_CONFIG, no klippy restart, no rpi-config_reset hazard, EVER. The box re-enrolls
# every boot via box.py's box:device_present seed, so this JSON is for cold-boot speed,
# NOT correctness. On first boot we migrate-read the legacy [auto_addr] mb_addr_table_uniids
# from printer.cfg if the JSON is absent, then use the JSON thereafter.

def _printer_base_dir():
    """Replicate box.py / base_info.py base-dir selection self-contained.
    Stock device: /etc/openwrt_release present -> /mnt/UDISK ; else /usr/data.
    Off-device the path won't exist and the JSON write is guarded (best-effort),
    so an offline import or a bench run never crashes."""
    try:
        if os.path.exists("/etc/openwrt_release"):
            return "/mnt/UDISK"
    except Exception:
        pass
    return "/usr/data"


# JSON persistence path. Mirrors box.py's <base>/creality/userdata/box/tn_data.json
# layout, in a sibling auto_addr/ dir so the two modules never collide.
UNIID_JSON_PATH = os.path.join(
    _printer_base_dir(), "creality", "userdata", "auto_addr", "uniids.json")


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

# Frame structure (constants used by data_pack / data_handler)
PACK_HEAD = 0xF7

# CRC-8/SMBUS polynomial
CRC8_POLY = 0x07

# Packet length / UID size limits
MAX_DATA_LEN = 100
MAX_UNIID_LEN = 12

# Online-status state machine
ONLINE_STATE_OFFLINE = 0
ONLINE_STATE_ONLINE = 1
ONLINE_STATE_INIT = 2
ONLINE_STATE_WAIT_FOR_ACK = 3

# Loss tolerance — N consecutive missed online-checks → offline
MAX_LOST_CNT = 3

# Function codes
CMD_GET_SLAVE_INFO = 0xA1
CMD_SET_SLAVE_ADDR = 0xA0
CMD_ONLINE_CHECK = 0xA2
CMD_GET_ADDR_TABLE = 0xA3
CMD_LOADER_TO_APP = 0x0B

# Status byte values
STATUS_OK = 0x00

# Operating mode reported by slave in its ACKs
MODE_APP = 0
MODE_LOADER = 1

# Broadcast / type-filtered broadcast addresses
BROADCAST_ADDR = 0xFF
BROADCAST_ADDR_MB = 0xFE
BROADCAST_ADDR_CLM = 0xFD
BROADCAST_ADDR_BTM = 0xFC

# Device types (also used as table-index keys, offset by DEV_TYPE_INDEX_OFFSET)
DEV_TYPE_MB = 1   # Material box (CFS)
DEV_TYPE_CLM = 2  # Closed-loop motor (S42C and similar)
DEV_TYPE_BTM = 3  # Belt-tension motor (CFS internal)
DEV_TYPE_INDEX_OFFSET = DEV_TYPE_MB

# Number of allocation retries
MAX_GET_TIMES = 2
MAX_SET_TIMES = 2

# Per-command response timeouts (seconds)
TIMEOUT_SHORT = 0.05
TIMEOUT_MEDIUM = 0.1
TIMEOUT_LONG = 1.0
# B1 TRANSPORT FIX (2026-06-30, b1-transport-decode/B1_FIX_DESIGN.md): the broadcast identify
# CMD_GET_SLAVE_INFO (0xA1, addr 0xFE) gets NO reply on an idle bus, so send_with_response held the
# shared serial_485 bus_lock the FULL TIMEOUT_LONG(1.0s) per DEAD scan, re-issued per-table each loop
# pass (~2s stacked). That starved directed 0x81/0x82 servo commands (runtime cut-cal set_stall_mode
# -> recv:None -- the servo never reached the wire before its own timeout). Stock serializes the same
# single-pending bus but does NOT hog the line; a real slave answers 0xA1 in ~6ms (stock decode). So
# the dead-scan no-answer window must be short: 0.1s = ~16x the ~6ms real answer, frees the lock fast,
# does not miss an enroll. (Enrollment of the box uses the 0xa3 seed path, unaffected.)
TIMEOUT_SCAN_BROADCAST = 0.1
# GET_ADDR_TABLE (0xa3) slow-boot timeout. FIX (2026-06-08, the 0xa3 timeout/contention race):
# the present box answers 0xa3 ~2.0 s LATE during the boot window (it is busy answering
# box.py's connect-init burst + serial_485's bus_lock is held up to ~2 s by other consumers'
# transactions ahead of us in the FIFO -- e.g. steer's 0x0a to absent 0x41 at to=2.0). At the
# old TIMEOUT_SHORT (0.05 s, retry=False), auto_addr's 0xa3 wait ALWAYS returned None before the
# reply landed; serial_485 has a SINGLE self.pending slot that it PURGES the instant the wait
# returns (send_with_response clears self.pending after comp.wait), so the late reply was dropped
# (no live matching pending, no registered 0xa3 callback) and slot 0x01 never mapped -> 0xa2
# never fired. This timeout must comfortably exceed (worst-case bus_lock wait ~2 s) + (box
# slow-boot reply ~0.04 s). 2.5 s covers it with margin without unduly stalling the one-shot
# initial set (the bail-on-no-progress logic still caps the number of 0xa3 attempts).
TIMEOUT_GET_ADDR_TABLE = 2.5

# Commands that should RETRY at the transport layer (serial_485 send_with_response does 3 tries
# when retry=True). GET_ADDR_TABLE is the only one that needs it: a single 0xa3 attempt can still
# lose the race if the bus_lock releases late, so let the transport re-send rather than depend on
# the next slow loop pass. (SET/ONLINE/INFO are re-issued by the loop itself, so no transport
# retry there.)
CMD_RETRY_MAP = {
    CMD_GET_ADDR_TABLE: True,
}

CMD_TIMEOUT_MAP = {
    CMD_GET_SLAVE_INFO: TIMEOUT_SCAN_BROADCAST,   # B1 fix: was TIMEOUT_LONG(1.0) -- hogged the bus_lock on the dead broadcast
    CMD_SET_SLAVE_ADDR: TIMEOUT_SHORT,
    CMD_GET_ADDR_TABLE: TIMEOUT_GET_ADDR_TABLE,
    CMD_ONLINE_CHECK: TIMEOUT_MEDIUM,
    CMD_LOADER_TO_APP: TIMEOUT_SHORT,
}

# Persistent printer.cfg section + key names (must match stock for compatibility)
PERSIST_SECTION = "auto_addr"
PERSIST_KEY_MAP = {
    DEV_TYPE_MB: "mb_addr_table_uniids",
    DEV_TYPE_CLM: "clm_addr_table_uniids",
    DEV_TYPE_BTM: "btm_addr_table_uniids",
}


# ---------------------------------------------------------------------------
# Data classes
# ---------------------------------------------------------------------------

@dataclass
class DataPackage:
    """Decoded RS-485 packet matching the on-wire format."""
    head: int
    slave_addr: int
    length: int
    status: int
    function_code: int
    data: List[int]
    crc: int


@dataclass
class FcAckData:
    """Parsed function-code ACK payload."""
    dev_type: int
    mode: int     # MODE_APP or MODE_LOADER
    uniid: List[int]


@dataclass
class AddrManager:
    """Per-slave tracking state."""
    addr: int                    # The address we want this slot to hold
    uniid: List[int] = field(default_factory=lambda: [0])
    mapped: int = 0              # 1 = this slot has a UID assigned to it
    online: int = ONLINE_STATE_OFFLINE
    acked: int = 0               # 1 = slave has acked SET_SLAVE_ADDR
    lost_cnt: int = 0            # consecutive missed online checks
    mode: int = MODE_APP


class DevTableMap:
    """Group of AddrManager slots for one device type."""

    def __init__(self, dev_type: int, broadcast_addr: int,
                 addr_manager_table: List[AddrManager]):
        self.dev_type = dev_type
        self.broadcast_addr = broadcast_addr
        self.addr_manager_table = addr_manager_table
        self.size = len(addr_manager_table)


def _make_mb_table() -> List[AddrManager]:
    """Fresh address table for material boxes (1..4)."""
    return [AddrManager(addr=a) for a in (0x01, 0x02, 0x03, 0x04)]


def _make_clm_table() -> List[AddrManager]:
    """Fresh address table for closed-loop motors (0x81..0x84)."""
    return [AddrManager(addr=a) for a in (0x81, 0x82, 0x83, 0x84)]


def _make_btm_table() -> List[AddrManager]:
    """Fresh address table for belt-tension motors (0x91..0x92)."""
    return [AddrManager(addr=a) for a in (0x91, 0x92)]


# ---------------------------------------------------------------------------
# CRC-8/SMBUS  (poly 0x07, init 0x00, no reflection, no final xor)
# ---------------------------------------------------------------------------

def crc8(data) -> int:
    crc = 0
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ CRC8_POLY) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


# ---------------------------------------------------------------------------
# Main module
# ---------------------------------------------------------------------------

class AutoAddr:
    """Klipper module that discovers and addresses RS-485 slave devices."""

    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.configfile = self.printer.lookup_object("configfile")
        self.gcode = self.printer.lookup_object("gcode")

        # Configurable knobs
        self.debug = config.getboolean("debug", False)
        self.enable_mb = config.getboolean("enable_mb", True)
        self.enable_clm = config.getboolean("enable_clm", False)  # default OFF: CLM pool 0x81-0x84 collides with the motor_control RS485 FOC servo at 0x81 (caused a key60 x_axes-NULL G28 shutdown 2026-06-20). Enable only with RS485 CLM steppers and no FOC-servo collision.
        self.enable_btm = config.getboolean("enable_btm", False)

        # Build per-type tables, only including the ones the user enabled
        self.dev_table_map_table: List[DevTableMap] = []
        if self.enable_mb:
            self.dev_table_map_table.append(
                DevTableMap(DEV_TYPE_MB, BROADCAST_ADDR_MB, _make_mb_table())
            )
        if self.enable_clm:
            self.dev_table_map_table.append(
                DevTableMap(DEV_TYPE_CLM, BROADCAST_ADDR_CLM, _make_clm_table())
            )
        if self.enable_btm:
            self.dev_table_map_table.append(
                DevTableMap(DEV_TYPE_BTM, BROADCAST_ADDR_BTM, _make_btm_table())
            )

        # Will be bound later — need klippy:ready for some
        self._serial = None
        self.print_stats = None
        self.uniid_changed = False

        # Last-persisted JSON snapshot, per device-type key. Lets _save_uniids be a
        # no-op when the rendered uniid set is identical to what is already on disk
        # (idempotent: no needless write, and never any restart-inducing save). Seeded
        # by _load_saved_uniids so an unchanged boot writes nothing.
        self._persisted_uniids = {}

        # SINGLE-OWNER ENROLL fallback bookkeeping (2026-06-08): box.py owns the boot-time MB
        # 0xa3 and seeds us via box:device_present. If that seed never arrives (box.py absent, or
        # a cold boot where box.py also can't reach the box), the steady-state loop runs a BOUNDED
        # MB 0xa3 fallback so a box still gets enrolled. We wait a few loop passes (grace) before
        # the fallback so we do not re-introduce the very boot contention we removed, and cap the
        # number of fallback rescans so a genuinely-absent box does not poll 0xa3 forever.
        self._loop_pass = 0
        self._mb_fallback_done = False
        self.MB_FALLBACK_GRACE_PASSES = 3   # let box.py's seed land first
        self.MB_FALLBACK_MAX_PASSES = 8     # then try our own 0xa3 for a bounded window

        # Load saved UID tables from printer.cfg (if any)
        for dev_table_map in self.dev_table_map_table:
            self._load_saved_uniids(dev_table_map)

        # Register G-code
        self.gcode.register_command(
            "PRINT_ADDR_TABLE", self.cmd_PRINT_ADDR_TABLE,
            desc="Print the current auto_addr device address table.",
        )

        # Decide when to trigger the initial address scan.
        # If a [motor_control] section exists AND has switch=1, motor_control
        # will fire `auto_addr:start` when it's good and ready (after motor
        # power-on). Otherwise we just run on klippy:ready.
        if (config.has_section("motor_control")
                and config.getsection("motor_control").getint("switch", 0) == 1):
            self.printer.register_event_handler(
                "auto_addr:start", self._on_auto_addr_start
            )
        else:
            self.printer.register_event_handler(
                "klippy:ready", self._on_auto_addr_start
            )

        self.printer.register_event_handler(
            "auto_addr:set_finished", self._on_set_finished
        )

        # FIX (2026-06-08, Candidate C cross-module seed): a box that box.py has ALREADY proven
        # present (it reads the state word AND the 12-byte uniid at addr 0x01 successfully, with
        # box.py's to=2.0 0xa3 that DOES land) emits `box:device_present` {addr, uniid}. We seed
        # the matching MB slot mapped+acked+ONLINE from that, so _online_check heartbeats it (0xa2)
        # WITHOUT auto_addr having to win its own contended cold-boot 0xa3 race. The seeded uniid
        # is the REAL one box.py read, so the box's 0xa2 ACK (which echoes its uniid) also confirms
        # the slot in _on_online_check_ack instead of climbing lost_cnt to OFFLINE. auto_addr's own
        # 0xa3 path (now with the raised TIMEOUT_GET_ADDR_TABLE + retry) stays the PRIMARY for cold
        # boot / non-box devices; this seed is supplemental and race-free for the already-addressed
        # box. Only the MB table is seeded (boxes are MB); CLM/BTM are untouched.
        self.printer.register_event_handler(
            "box:device_present", self._on_box_device_present
        )

        self._dprintf("auto_addr init: tables=%s",
                      [name_for(t.dev_type) for t in self.dev_table_map_table])

    # ----- persistent UID table (JSON-backed, rpi-latch-safe) -----

    def _read_uniid_json(self) -> dict:
        """Read the whole JSON store: {persist_key: [[byte,...], ...], ...}.
        Returns {} if the file is absent or unreadable (never raises)."""
        try:
            with open(UNIID_JSON_PATH, "r") as fh:
                data = json.load(fh)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def _load_saved_uniids(self, dev_table_map: DevTableMap) -> None:
        """Restore one device-type table from the JSON store. If the JSON has no
        entry for this key (first boot after the JSON migration, or fresh install),
        fall back to migrate-reading the LEGACY [auto_addr] mb/clm/btm_addr_table_uniids
        config key once — so an existing stock/round-4 printer keeps its addresses.
        Either way the result is recorded in self._persisted_uniids so an unchanged
        boot performs ZERO writes (and zero SAVE_CONFIG, which no longer exists here)."""
        name = PERSIST_KEY_MAP[dev_table_map.dev_type]

        rows = self._read_uniid_json().get(name)
        source = "json"
        if rows is None:
            # Migration path: read the legacy config key exactly once.
            rows = self._migrate_legacy_config_uniids(dev_table_map)
            source = "legacy-config"
        if rows is None:
            self._dprintf("auto_addr: no saved %s (first boot or first install)", name)
            return

        if len(rows) != dev_table_map.size:
            self._dprintf(
                "auto_addr: saved %s has %d rows but expected %d — ignoring",
                name, len(rows), dev_table_map.size)
            return

        for i in range(dev_table_map.size):
            uid = [int(b) for b in rows[i]]
            dev_table_map.addr_manager_table[i].uniid = list(uid)
            # Non-zero saved UID = previously mapped; restore mapped+init flags
            if len(uid) >= 1 and uid[0] != 0:
                dev_table_map.addr_manager_table[i].mapped = 1
                dev_table_map.addr_manager_table[i].online = ONLINE_STATE_INIT
            self._dprintf("auto_addr restored (%s) %s[%d]: addr=0x%02X uniid=%s",
                          source, name, i,
                          dev_table_map.addr_manager_table[i].addr,
                          dev_table_map.addr_manager_table[i].uniid)

        # Record the loaded snapshot so a later _save_uniids with the same data is a no-op.
        self._persisted_uniids[name] = self._render_rows(dev_table_map)
        # If we just migrated from legacy config, write the JSON now so the next boot
        # reads the JSON (and never re-touches the config). This is a plain file write
        # — NO SAVE_CONFIG, NO restart.
        if source == "legacy-config":
            self._write_uniid_json()

    def _migrate_legacy_config_uniids(self, dev_table_map: DevTableMap):
        """One-time read of the legacy [auto_addr] *_addr_table_uniids config key.
        Returns a list-of-lists of ints, or None if the key is absent/malformed."""
        name = PERSIST_KEY_MAP[dev_table_map.dev_type]
        if self.config.get(name, None) is None:
            return None

        def parse_int(value: str) -> int:
            v = value.strip()
            if v.startswith("0x") or v.startswith("0X"):
                return int(v, 16)
            return int(v)

        try:
            uniids = self.config.getlists(name, seps=(",", "\n"), parser=parse_int)
        except Exception:
            return None
        return [list(row) for row in uniids]

    def _render_rows(self, dev_table_map: DevTableMap):
        """Canonical list-of-lists-of-ints snapshot of a table's uniids (for both the
        JSON file and the change-detection comparison)."""
        return [[int(b) for b in slot.uniid]
                for slot in dev_table_map.addr_manager_table]

    def _write_uniid_json(self) -> None:
        """Persist the in-memory snapshot (self._persisted_uniids) to the JSON file.
        Best-effort: creates the dir, writes atomically via a temp file. NEVER raises,
        NEVER calls SAVE_CONFIG, NEVER triggers a klippy restart."""
        try:
            d = os.path.dirname(UNIID_JSON_PATH)
            if not os.path.isdir(d):
                os.makedirs(d)
            tmp = UNIID_JSON_PATH + ".tmp"
            with open(tmp, "w") as fh:
                json.dump(self._persisted_uniids, fh)
            os.replace(tmp, UNIID_JSON_PATH)
            self._dprintf("auto_addr: uniid JSON written -> %s", UNIID_JSON_PATH)
        except Exception as exc:
            logger.warning("auto_addr: uniid JSON write failed (%s) — UID table "
                           "persistence may not survive reboot; box re-enrolls via "
                           "the box:device_present seed regardless", exc)

    def _save_uniids(self, dev_table_map: DevTableMap) -> None:
        """Persist one device-type table — ONLY if its uniid set genuinely changed vs
        what is already on disk. CHANGE FROM ROUND-4: this writes a JSON file instead of
        calling SAVE_CONFIG, so it NEVER forces a klippy restart and NEVER config_resets
        the linux 'rpi' MCU (the key298 boot-brick root cause). A normal boot where the
        box re-enrolls with the same uniid renders an identical snapshot and writes
        nothing at all."""
        name = PERSIST_KEY_MAP[dev_table_map.dev_type]
        rendered = self._render_rows(dev_table_map)
        if self._persisted_uniids.get(name) == rendered:
            self._dprintf("auto_addr: _save_uniids(%s) no change — skipping write", name)
            return
        self._persisted_uniids[name] = rendered
        self._write_uniid_json()

    # ----- helper for debug logging -----

    def _dprintf(self, msg: str, *args) -> None:
        if self.debug:
            logger.info(msg, *args)
        else:
            logger.debug(msg, *args)

    # ----- packet build / send / receive -----

    def _pack(self, slave_addr: int, function_code: int,
              data: List[int]) -> DataPackage:
        pkg = DataPackage(
            head=PACK_HEAD,
            slave_addr=slave_addr,
            length=len(data) + 3,        # status + fc + crc
            status=STATUS_OK,
            function_code=function_code,
            data=list(data),
            crc=0,
        )
        crc_buf = [pkg.length, pkg.status, pkg.function_code] + pkg.data
        pkg.crc = crc8(crc_buf)
        return pkg

    def _send(self, pkg: DataPackage) -> None:
        if self._serial is None:
            logger.warning("auto_addr: serial_485 not bound — dropping packet")
            return
        wire = (bytes([pkg.slave_addr]) +
                bytes([pkg.length]) +
                bytes([pkg.status]) +
                bytes([pkg.function_code]) +
                bytes(int(b) for b in pkg.data))
        timeout = CMD_TIMEOUT_MAP[pkg.function_code]
        # FIX (2026-06-08): per-command transport retry. 0xa3 GET_ADDR_TABLE retries (3 tries in
        # serial_485) so a single attempt that loses the bus_lock race still lands; everything
        # else stays single-shot (the discovery loop re-issues them itself).
        retry = CMD_RETRY_MAP.get(pkg.function_code, False)
        # serial_485 handles HEAD prefixing and CRC trailer itself
        response = self._serial.cmd_send_data_with_response(wire, timeout, retry)
        if response is None:
            self._dprintf("auto_addr: no response to fc=0x%02X addr=0x%02X",
                          pkg.function_code, pkg.slave_addr)
            return
        self._handle_response(response)

    def _handle_response(self, raw: bytes) -> None:
        """Decode a response packet and update tables."""
        if len(raw) < 6:
            self._dprintf("auto_addr: response too short (%d bytes)", len(raw))
            return
        # ret: [head, addr, len, status, fc, ...data..., crc]
        # (head is consumed by serial_485 in some configurations; tolerate both)
        if raw[0] == PACK_HEAD:
            offset = 1
        else:
            offset = 0
        try:
            pkg = DataPackage(
                head=PACK_HEAD,
                slave_addr=raw[offset],
                length=raw[offset + 1],
                status=raw[offset + 2],
                function_code=raw[offset + 3],
                data=[b for b in raw[offset + 4:-1]],
                crc=raw[-1],
            )
        except IndexError:
            self._dprintf("auto_addr: malformed response %s", raw.hex())
            return

        if pkg.status != STATUS_OK:
            self._dprintf("auto_addr: slave reported status 0x%02X", pkg.status)
            return

        if not pkg.data or len(pkg.data) < 2:
            self._dprintf("auto_addr: empty ACK payload")
            return

        ack = FcAckData(
            dev_type=pkg.data[0],
            mode=pkg.data[1],
            uniid=pkg.data[2:],
        )
        if not self._is_dev_type_valid(ack.dev_type):
            self._dprintf("auto_addr: unknown dev_type %d", ack.dev_type)
            return

        # Update mode (loader vs app) tracking
        table = self._table_for_dev_type(ack.dev_type)
        if table is not None:
            for slot in table.addr_manager_table:
                if slot.uniid == ack.uniid:
                    slot.mode = ack.mode
                    if ack.mode == MODE_LOADER:
                        self._dprintf("auto_addr: addr=0x%02X in LOADER mode",
                                      slot.addr)
                    break

        # Dispatch
        if pkg.function_code == CMD_SET_SLAVE_ADDR:
            self._on_set_slave_addr_ack(pkg, ack)
        elif pkg.function_code == CMD_GET_SLAVE_INFO:
            self._on_get_slave_info_ack(pkg, ack)
        elif pkg.function_code == CMD_ONLINE_CHECK:
            self._on_online_check_ack(pkg, ack)
        elif pkg.function_code == CMD_GET_ADDR_TABLE:
            self._on_get_addr_table_ack(pkg, ack)
        else:
            self._dprintf("auto_addr: unknown function code 0x%02X",
                          pkg.function_code)

        if self.uniid_changed and table is not None:
            self.uniid_changed = False
            self._save_uniids(table)

    # ----- per-function-code ACK handlers -----

    def _on_set_slave_addr_ack(self, pkg: DataPackage, ack: FcAckData) -> None:
        table = self._table_for_dev_type(ack.dev_type)
        if table is None:
            return
        for slot in table.addr_manager_table:
            if (slot.online in (ONLINE_STATE_INIT, ONLINE_STATE_WAIT_FOR_ACK)
                    and slot.addr == pkg.slave_addr
                    and slot.uniid == ack.uniid
                    and slot.acked == 0):
                slot.acked = 1
                slot.online = ONLINE_STATE_ONLINE
                slot.lost_cnt = 0
                self._dprintf("auto_addr: addr=0x%02X SET_ADDR ack'd", slot.addr)
                break

    def _on_get_slave_info_ack(self, pkg: DataPackage, ack: FcAckData) -> None:
        table = self._table_for_dev_type(ack.dev_type)
        if table is None:
            return
        self._dprintf("auto_addr: GET_SLAVE_INFO uniid=%s", ack.uniid)
        addr = self._allocate_addr(ack.uniid, table.addr_manager_table)
        if addr < 0:
            self._dprintf("auto_addr: no free slot for uniid=%s — pool full",
                          ack.uniid)
        else:
            self._dprintf("auto_addr: allocated addr=0x%02X", addr)

    def _on_online_check_ack(self, pkg: DataPackage, ack: FcAckData) -> None:
        table = self._table_for_dev_type(ack.dev_type)
        if table is None:
            return
        for slot in table.addr_manager_table:
            if slot.addr == pkg.slave_addr and slot.uniid == ack.uniid:
                slot.acked = 1
                slot.online = ONLINE_STATE_ONLINE
                slot.lost_cnt = 0
                self._dprintf("auto_addr: addr=0x%02X online_check OK", slot.addr)
                break

    def _on_get_addr_table_ack(self, pkg: DataPackage, ack: FcAckData) -> None:
        table = self._table_for_dev_type(ack.dev_type)
        if table is None:
            return
        for slot in table.addr_manager_table:
            if slot.addr == pkg.slave_addr:
                slot.uniid = list(ack.uniid)
                slot.mapped = 1
                slot.acked = 1
                slot.online = ONLINE_STATE_ONLINE
                slot.lost_cnt = 0
                self.uniid_changed = True
                self._dprintf("auto_addr: addr=0x%02X GET_ADDR_TABLE updated",
                              slot.addr)
                break

    # ----- address allocation algorithm -----

    def _allocate_addr(self, uniid: List[int],
                       table: List[AddrManager]) -> int:
        """Three-method allocation strategy (kept identical to upstream):

        1) Reuse a slot whose UID matches and that's currently offline/init.
        2) Allocate to the first never-mapped slot.
        3) Override an offline-but-mismatched slot.

        Returns the address allocated, or -1 if no slot fits.
        """
        # Method 1: exact-UID match on an offline/init slot
        for slot in table:
            if slot.mapped == 1:
                if slot.online in (ONLINE_STATE_OFFLINE, ONLINE_STATE_INIT):
                    if uniid == slot.uniid:
                        slot.online = ONLINE_STATE_WAIT_FOR_ACK
                        self._dprintf(
                            "auto_addr: alloc method 1 addr=0x%02X", slot.addr
                        )
                        return slot.addr
                elif slot.online == ONLINE_STATE_ONLINE and uniid == slot.uniid:
                    # Slave was online but we got a broadcast response from it
                    # → must have rebooted. Re-arm and retry allocation.
                    self._dprintf(
                        "auto_addr: addr=0x%02X looks like it rebooted "
                        "(broadcast ACK on previously-online); rearming",
                        slot.addr
                    )
                    slot.online = ONLINE_STATE_WAIT_FOR_ACK
                    slot.acked = 0
                    return -1

        # Method 2: never-mapped slot
        for slot in table:
            if slot.mapped == 0:
                slot.mapped = 1
                slot.online = ONLINE_STATE_WAIT_FOR_ACK
                slot.uniid = list(uniid)
                self.uniid_changed = True
                self._dprintf("auto_addr: alloc method 2 addr=0x%02X", slot.addr)
                return slot.addr

        # Method 3: offline mismatched UID
        for slot in table:
            if slot.mapped == 1 and slot.online in (
                    ONLINE_STATE_OFFLINE, ONLINE_STATE_INIT):
                if slot.uniid != uniid:
                    slot.uniid = list(uniid)
                    slot.mapped = 1
                    slot.online = ONLINE_STATE_WAIT_FOR_ACK
                    self.uniid_changed = True
                    self._dprintf(
                        "auto_addr: alloc method 3 (override) addr=0x%02X",
                        slot.addr
                    )
                    return slot.addr

        return -1

    # ----- table lookup helpers -----

    def _is_dev_type_valid(self, dev_type: int) -> bool:
        return dev_type in (DEV_TYPE_MB, DEV_TYPE_CLM, DEV_TYPE_BTM)

    def _table_for_dev_type(self, dev_type: int) -> Optional[DevTableMap]:
        for t in self.dev_table_map_table:
            if t.dev_type == dev_type:
                return t
        return None

    # ----- communication-level wrappers -----

    def _comm_get_slave_info(self, dev_table_map: DevTableMap) -> None:
        send_data = [dev_table_map.broadcast_addr, dev_table_map.broadcast_addr]
        self._send(self._pack(dev_table_map.broadcast_addr,
                              CMD_GET_SLAVE_INFO, send_data))

    def _comm_set_slave_addr(self, broadcast_addr: int, addr: int,
                             uniid: List[int]) -> None:
        send_data = [addr] + list(uniid)
        self._send(self._pack(broadcast_addr, CMD_SET_SLAVE_ADDR, send_data))

    def _comm_online_check(self, addr: int) -> None:
        self._send(self._pack(addr, CMD_ONLINE_CHECK, []))

    def _comm_get_addr_table(self, addr: int) -> None:
        self._send(self._pack(addr, CMD_GET_ADDR_TABLE, []))

    def _comm_loader_to_app(self) -> None:
        self._send(self._pack(BROADCAST_ADDR, CMD_LOADER_TO_APP, [0x01]))

    # ----- mid-level operations -----

    def _get_addr_table(self, dev_table_map: DevTableMap,
                        initial: bool = False) -> None:
        self._dprintf("auto_addr: get_addr_table dev_type=%s",
                      name_for(dev_table_map.dev_type))
        # SINGLE-OWNER ENROLL (2026-06-08): box.py is the SOLE boot-time 0xa3 owner for the MB
        # (CFS box) slots. On the live wire two 0xa3 callers for addr 0x01 -- box.py's
        # create_connect (to=2.0) and auto_addr's own 0xa3 -- compete for the box's SINGLE boot
        # 0xa3 reply (the binary transport interleaves box.py's connect burst with auto_addr's
        # pending 0xa3 and routes the one reply to box.py; auto_addr logs "no response"). Raising
        # auto_addr's timeout cannot conjure a second reply. So during the INITIAL set, auto_addr
        # does NOT send its own MB 0xa3 -- it lets box.py read the uniid and emit
        # box:device_present, which _on_box_device_present uses to enroll the slot (mapped+online+
        # acked) WITHOUT a race. auto_addr stays the owner for CLM/BTM (box.py does not talk to
        # those) and for any MB slot that is STILL unmapped once the steady-state loop runs (the
        # loop calls _get_addr_table with initial=False as a fallback, e.g. if box.py is absent or
        # the seed never arrived). This removes the two-caller contention entirely.
        if initial and dev_table_map.dev_type == DEV_TYPE_MB and self.enable_mb:
            self._dprintf(
                "auto_addr: initial MB 0xa3 deferred to box.py seed (single-owner enroll)")
            return
        # Bail-on-no-progress: absent MB slots and silent CLM motors will NEVER
        # bring online_n up to dev_table_map.size, so looping the full
        # MAX_GET_TIMES on them just burns per-command timeouts and (worse) keeps
        # the one-shot initial set from finishing. We still poll every
        # not-yet-online slot each pass (the present box answers on pass 1 and
        # gets mapped), but as soon as a full retry pass yields NO new online
        # progress we stop. MAX_GET_TIMES remains the hard upper bound.
        # Baseline = slots already online (e.g. restored). A pass that does not
        # raise the count above the baseline is "no progress" and we bail.
        prev_online_n = sum(1 for s in dev_table_map.addr_manager_table
                            if s.online == ONLINE_STATE_ONLINE)
        for _try in range(MAX_GET_TIMES):
            for slot in dev_table_map.addr_manager_table:
                if slot.online != ONLINE_STATE_ONLINE:
                    self._comm_get_addr_table(slot.addr)
            online_n = sum(1 for s in dev_table_map.addr_manager_table
                           if s.online == ONLINE_STATE_ONLINE)
            # Success early-return: every slot present and online (all-present case)
            if online_n == dev_table_map.size:
                return
            # No-progress bail: this pass onlined nothing new vs the prior count,
            # so the remaining slots are absent/silent — don't keep waiting.
            if online_n <= prev_online_n:
                self._dprintf(
                    "auto_addr: get_addr_table dev_type=%s no new progress "
                    "(online=%d/%d) — bailing",
                    name_for(dev_table_map.dev_type), online_n,
                    dev_table_map.size)
                return
            prev_online_n = online_n

    def _mb_fallback_rescan(self) -> None:
        """Steady-state fallback for the single-owner enroll. box.py owns the boot MB 0xa3 and
        seeds us via box:device_present; this runs auto_addr's OWN 0xa3 for the MB table ONLY if
        that seed never arrived (cold boot / box.py absent). Bounded: starts after a grace window
        (so box.py's seed lands first, no re-introduced contention) and stops the moment any MB
        slot is mapped or the bounded window expires."""
        if self._mb_fallback_done or not self.enable_mb:
            return
        table = self._table_for_dev_type(DEV_TYPE_MB)
        if table is None:
            self._mb_fallback_done = True
            return
        # Already enrolled (by the box:device_present seed OR a prior fallback pass)? Done.
        if any(s.mapped == 1 for s in table.addr_manager_table):
            self._mb_fallback_done = True
            return
        # Grace: give box.py's seed a few passes to arrive before we contend with our own 0xa3.
        if self._loop_pass <= self.MB_FALLBACK_GRACE_PASSES:
            return
        # Bounded window: stop after MB_FALLBACK_MAX_PASSES so an absent box is not polled forever.
        if self._loop_pass > self.MB_FALLBACK_MAX_PASSES:
            self._dprintf("auto_addr: MB fallback 0xa3 window closed (no box, no seed)")
            self._mb_fallback_done = True
            return
        # No seed arrived and no MB slot mapped -> run our own 0xa3 (raised timeout + retry) for
        # the unmapped slots, exactly as the initial set would have, now uncontended.
        for slot in table.addr_manager_table:
            if slot.online != ONLINE_STATE_ONLINE:
                self._comm_get_addr_table(slot.addr)
        if any(s.mapped == 1 for s in table.addr_manager_table):
            self._dprintf("auto_addr: MB fallback 0xa3 enrolled a box (no seed had arrived)")
            self._mb_fallback_done = True

    def _set_addr_table(self, dev_table_map: DevTableMap) -> None:
        self._dprintf("auto_addr: set_addr_table dev_type=%s",
                      name_for(dev_table_map.dev_type))
        # Bail-on-no-progress (same rationale as _get_addr_table): a slot stuck
        # in INIT whose slave never answers SET_SLAVE_ADDR will never move to
        # ONLINE, so valid_n never reaches mapped_cnt. Track online progress and
        # stop once a full pass adds nothing new. MAX_SET_TIMES is the cap.
        prev_valid_n = sum(1 for s in dev_table_map.addr_manager_table
                           if s.online == ONLINE_STATE_ONLINE)
        for _try in range(MAX_SET_TIMES):
            mapped_cnt = 0
            for slot in dev_table_map.addr_manager_table:
                if (slot.mapped == 1
                        and slot.online == ONLINE_STATE_INIT):
                    mapped_cnt += 1
                    self._comm_set_slave_addr(
                        dev_table_map.broadcast_addr, slot.addr, slot.uniid
                    )
            valid_n = sum(1 for s in dev_table_map.addr_manager_table
                          if s.online == ONLINE_STATE_ONLINE)
            # Success early-return: every mapped slot acked (all-present case)
            if valid_n == mapped_cnt:
                return
            # No-progress bail: nothing new came online this pass — the pending
            # slot(s) are silent, so don't keep re-broadcasting and waiting.
            if valid_n <= prev_valid_n:
                self._dprintf(
                    "auto_addr: set_addr_table dev_type=%s no new progress "
                    "(online=%d, pending=%d) — bailing",
                    name_for(dev_table_map.dev_type), valid_n, mapped_cnt)
                return
            prev_valid_n = valid_n

    def _scan_slave_info(self, dev_table_map: DevTableMap) -> None:
        active_n = sum(
            1 for s in dev_table_map.addr_manager_table
            if s.online in (ONLINE_STATE_ONLINE, ONLINE_STATE_WAIT_FOR_ACK)
        )
        if active_n == dev_table_map.size:
            return   # everyone's already accounted for
        self._comm_get_slave_info(dev_table_map)

    def _set_slave_addr_pending(self, dev_table_map: DevTableMap) -> None:
        """Re-issue SET_SLAVE_ADDR for any slot still waiting for ACK."""
        for slot in dev_table_map.addr_manager_table:
            if slot.mapped == 1 and slot.online == ONLINE_STATE_WAIT_FOR_ACK:
                self._comm_set_slave_addr(
                    dev_table_map.broadcast_addr, slot.addr, slot.uniid
                )

    def _online_check(self, dev_table_map: DevTableMap) -> None:
        for slot in dev_table_map.addr_manager_table:
            if slot.mapped == 1:
                slot.lost_cnt += 1
                self._comm_online_check(slot.addr)
                if slot.lost_cnt > MAX_LOST_CNT:
                    slot.online = ONLINE_STATE_OFFLINE
                    slot.acked = 0
                    self._dprintf("auto_addr: addr=0x%02X went OFFLINE",
                                  slot.addr)

    def _loader_check(self, dev_table_map: DevTableMap) -> bool:
        """If any slave in this table is stuck in loader mode, broadcast a
        LOADER_TO_APP. Return True if we sent (caller can break the loop).
        """
        for slot in dev_table_map.addr_manager_table:
            if slot.mode == MODE_LOADER:
                self._comm_loader_to_app()
                return True
        return False

    # ----- event callbacks (called via reactor) -----

    def _on_auto_addr_start(self) -> None:
        # Bind serial_485 + print_stats now (klippy:ready will have fired)
        self._serial = self.printer.lookup_object(
            "serial_485 serial485", default=None
        )
        if self._serial is None:
            logger.warning(
                "auto_addr: [serial_485 serial485] not configured — "
                "auto-addressing will run idle."
            )
            return
        self.print_stats = self.printer.lookup_object("print_stats", default=None)
        self.reactor.register_callback(self._process_initial_set)

    def _on_set_finished(self) -> None:
        # After initial set, run continuous loop
        self.reactor.register_callback(self._process_loop)

    def _on_box_device_present(self, addr: int, uniid) -> None:
        """Candidate C seed: box.py confirmed a real box at `addr` and read its `uniid`.
        Seed the matching MB slot mapped+acked+ONLINE so the 0xa2 heartbeat starts even if
        auto_addr's own 0xa3 lost the boot race. Idempotent + best-effort: a bad/empty uniid or
        an unknown addr is logged and ignored; never raises (it runs off another module's event).

        The seeded uniid is the REAL one box.py read, so the box's 0xa2 ONLINE_CHECK ACK (which
        echoes its uniid) matches in _on_online_check_ack and KEEPS the slot online, rather than
        the heartbeat firing into a uniid-mismatch and ticking lost_cnt to OFFLINE.
        Only the MB table is touched (boxes are MB)."""
        try:
            table = self._table_for_dev_type(DEV_TYPE_MB)
            if table is None:
                self._dprintf("auto_addr: box:device_present but MB table disabled — ignoring")
                return
            uid = list(uniid) if uniid else []
            for slot in table.addr_manager_table:
                if slot.addr == addr:
                    if slot.online == ONLINE_STATE_ONLINE and slot.mapped == 1:
                        # Already enrolled (auto_addr's own 0xa3 won, or a prior seed) — only
                        # refresh the uniid if the box gave us a real one and ours is empty/stale.
                        if uid and slot.uniid != uid:
                            slot.uniid = uid
                            self.uniid_changed = True
                            self._save_uniids(table)
                        self._dprintf(
                            "auto_addr: box:device_present 0x%02X already online — refreshed",
                            addr)
                        return
                    slot.mapped = 1
                    slot.acked = 1
                    slot.online = ONLINE_STATE_ONLINE
                    slot.lost_cnt = 0
                    if uid:
                        slot.uniid = uid
                    self.uniid_changed = True
                    self._dprintf(
                        "auto_addr: SEEDED MB slot addr=0x%02X from box:device_present "
                        "(uniid=%s) — 0xa2 heartbeat will now ping it", addr, slot.uniid)
                    # Persist the seed for cold-boot speed. _save_uniids now writes a JSON
                    # file ONLY on a genuine uniid change — it NEVER calls SAVE_CONFIG and
                    # NEVER triggers a klippy restart, so a normal boot (box re-enrolling with
                    # the same uniid loaded from JSON) writes nothing and the rpi MCU is never
                    # config_reset. This is the load-bearing key298 deploy-safety fix.
                    try:
                        self._save_uniids(table)
                        self.uniid_changed = False
                    except Exception:
                        logger.warning("auto_addr: save after seed failed (non-fatal)")
                    return
            self._dprintf("auto_addr: box:device_present addr=0x%02X not in MB pool — ignoring",
                          addr)
        except Exception:
            logger.exception("auto_addr: _on_box_device_present failed (non-fatal)")

    def _process_initial_set(self, eventtime: float) -> float:
        # The INVARIANT here is that the heartbeat loop starts. The upfront
        # set+get is best-effort: present devices (the box) map on the first
        # pass, absent/silent ones (empty MB slots, silent S42C) simply don't.
        # A per-table step raising or a single silent table must NOT prevent
        # set_finished from firing — otherwise _process_loop (and the 0xa2
        # heartbeat) never starts. So each table's set/get is wrapped, and
        # set_finished is sent unconditionally after the loop.
        for t in self.dev_table_map_table:
            try:
                self._set_addr_table(t)
                # initial=True: for the MB table this DEFERS the 0xa3 to box.py's seed
                # (single-owner enroll); CLM/BTM still send their own 0xa3 here.
                self._get_addr_table(t, initial=True)
            except Exception:
                logger.exception(
                    "auto_addr: initial set/get for %s failed — continuing "
                    "(heartbeat will still start)", name_for(t.dev_type))
        self._dprintf("auto_addr: initial set + get complete")
        self.printer.send_event("auto_addr:set_finished")
        return self.reactor.NEVER

    def _process_loop(self, eventtime: float) -> float:
        """Continuous discovery + online-check loop.

        Runs every 1 second (or 10 seconds while printing/paused, to keep
        traffic light during long moves). Cooperates with optional
        `box.box_action.heart_process_enable` if present (e.g. during a
        manual filament-load procedure the box module pauses us).
        """
        box_obj = self.printer.lookup_object("box", None)
        mc_obj = self.printer.lookup_object("motor_control", None)
        while True:
            if self.printer.is_shutdown():
                return self.reactor.NEVER

            # BUS-OWNERSHIP DEFER (B1 runtime, 2026-06-30): motor_control briefly OWNS the shared
            # 0xF7 bus for its echo-critical servo handshakes -- the boot enumerate AND the runtime
            # cut-cal 0x03 arm / 0x02 exit. While it does, our fe..a1 scan must stay off the bus so
            # the servo's echo is not starved (the recv:None failure). Use a SHORT re-check (0.2s),
            # NOT the 10s filament-op pause, so we resume the moment motor_control releases -- the
            # window is sub-second and the 0xa2 keepalive must not stall long enough to drop the CFS.
            if mc_obj is not None and getattr(mc_obj, "bus_owned", False):
                self.reactor.pause(self.reactor.monotonic() + 0.2)
                continue

            # Skip while box is doing a manual filament op
            if box_obj is not None:
                hp = getattr(box_obj, "box_action", None)
                if hp is not None and hasattr(hp, "heart_process_enable"):
                    enabled = hp.heart_process_enable
                    if hasattr(enabled, "__iter__"):
                        if not all(enabled):
                            self.reactor.pause(self.reactor.monotonic() + 10.0)
                            continue
                    elif not enabled:
                        self.reactor.pause(self.reactor.monotonic() + 10.0)
                        continue

            # Pick poll interval based on print state
            if (self.print_stats is not None
                    and self.print_stats.state in ("printing", "pause")):
                interval = 10.0
            else:
                interval = 1.0

            # SCAN: broadcast for new slaves, set their addresses
            for t in self.dev_table_map_table:
                self._scan_slave_info(t)
                self._set_slave_addr_pending(t)

            # MB SINGLE-OWNER FALLBACK: box.py owns the boot MB 0xa3 (its seed enrolls the box).
            # Only if no MB slot got mapped (no seed arrived) after a short grace window do we run
            # auto_addr's OWN 0xa3 for the unmapped MB slots, bounded, so a cold boot with no
            # box.py seed still enrolls. Once any MB slot is mapped (by seed OR this fallback),
            # we stop — the contention we removed does not come back.
            self._loop_pass += 1
            self._mb_fallback_rescan()

            # HEALTH: ping each known slave; mark offline if missing
            for t in self.dev_table_map_table:
                self._online_check(t)

            # LOADER: if any slave is in loader mode, broadcast LOADER_TO_APP
            for t in self.dev_table_map_table:
                if self._loader_check(t):
                    break

            self.reactor.pause(self.reactor.monotonic() + interval)

    # ----- G-code -----

    def cmd_PRINT_ADDR_TABLE(self, gcmd):
        """Dump the address tables to the G-code console."""
        for t in self.dev_table_map_table:
            gcmd.respond_info("--- %s ---" % name_for(t.dev_type))
            for slot in t.addr_manager_table:
                uniid_hex = ",".join("0x%02X" % b for b in slot.uniid)
                gcmd.respond_info(
                    "addr=0x%02X uniid=[%s] mapped=%d online=%d "
                    "acked=%d lost=%d mode=%d" % (
                        slot.addr, uniid_hex,
                        slot.mapped, slot.online,
                        slot.acked, slot.lost_cnt, slot.mode,
                    )
                )

    # ----- public status -----

    def get_status(self, eventtime=None):
        result = {}
        for t in self.dev_table_map_table:
            key = name_for(t.dev_type).lower()
            result[key] = [
                {
                    "addr": "0x%02X" % slot.addr,
                    "uniid": slot.uniid,
                    "mapped": bool(slot.mapped),
                    "online": slot.online == ONLINE_STATE_ONLINE,
                    "acked": bool(slot.acked),
                    "mode": "loader" if slot.mode == MODE_LOADER else "app",
                }
                for slot in t.addr_manager_table
            ]
        return result


# ---------------------------------------------------------------------------
# Convenience: dev-type name lookup
# ---------------------------------------------------------------------------

def name_for(dev_type: int) -> str:
    return {
        DEV_TYPE_MB: "MB (material box / CFS)",
        DEV_TYPE_CLM: "CLM (closed-loop motor / S42C)",
        DEV_TYPE_BTM: "BTM (belt-tension motor)",
    }.get(dev_type, "UNKNOWN(%d)" % dev_type)


# ---------------------------------------------------------------------------
# Klipper load entry point
# ---------------------------------------------------------------------------

def load_config(config):
    """Entry point — Klipper calls this when `[auto_addr]` is in printer.cfg."""
    return AutoAddr(config)
