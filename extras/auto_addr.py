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
# algorithm preserves the UID→address mapping in `printer.cfg`'s save-config
# (#*#) section so that after a power cycle each slave gets the SAME address
# it had before, where possible.
#
# Klipper G-code commands:
#   PRINT_ADDR_TABLE            Dumps the current address/UID/state table
#
# Config example:
#   [auto_addr]
#   debug: 0                            # set to 1 for verbose logging
#   enable_mb: True                     # set False if you have no CFS boxes
#   enable_clm: True                    # set False if you have no S42C smart steppers
#   enable_btm: False                   # belt-tension motors default off
#
# Events emitted on the Klipper bus (for other modules to hook):
#   auto_addr:start                     — fired by motor_control during cold start
#   auto_addr:set_finished              — after initial broadcast set is done
#   auto_addr:get_finished               — after periodic address-table read

import logging
import copy
from dataclasses import dataclass, field
from typing import List, Optional


logger = logging.getLogger(__name__)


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

CMD_TIMEOUT_MAP = {
    CMD_GET_SLAVE_INFO: TIMEOUT_LONG,
    CMD_SET_SLAVE_ADDR: TIMEOUT_SHORT,
    CMD_GET_ADDR_TABLE: TIMEOUT_SHORT,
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
        self.enable_clm = config.getboolean("enable_clm", True)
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

        self._dprintf("auto_addr init: tables=%s",
                      [name_for(t.dev_type) for t in self.dev_table_map_table])

    # ----- persistent UID table -----

    def _load_saved_uniids(self, dev_table_map: DevTableMap) -> None:
        name = PERSIST_KEY_MAP[dev_table_map.dev_type]
        if self.config.get(name, None) is None:
            self._dprintf("auto_addr: no saved %s (first boot or first install)", name)
            return

        def parse_int(value: str) -> int:
            v = value.strip()
            if v.startswith("0x") or v.startswith("0X"):
                return int(v, 16)
            return int(v)

        uniids = self.config.getlists(name, seps=(",", "\n"), parser=parse_int)
        if len(uniids) != dev_table_map.size:
            self._dprintf(
                "auto_addr: saved %s has %d rows but expected %d — ignoring",
                name, len(uniids), dev_table_map.size
            )
            return

        for i in range(dev_table_map.size):
            dev_table_map.addr_manager_table[i].uniid = list(uniids[i])
            # Non-zero saved UID = previously mapped; restore mapped+init flags
            if len(uniids[i]) >= 1 and uniids[i][0] != 0:
                dev_table_map.addr_manager_table[i].mapped = 1
                dev_table_map.addr_manager_table[i].online = ONLINE_STATE_INIT
            self._dprintf("auto_addr restored %s[%d]: addr=0x%02X uniid=%s",
                          name, i,
                          dev_table_map.addr_manager_table[i].addr,
                          dev_table_map.addr_manager_table[i].uniid)

    def _save_uniids(self, dev_table_map: DevTableMap) -> None:
        name = PERSIST_KEY_MAP[dev_table_map.dev_type]
        rows = []
        for slot in dev_table_map.addr_manager_table:
            row_bytes = ["0x%02X" % b for b in slot.uniid]
            rows.append(", ".join(row_bytes))
        rendered = "\n  " + "\n  ".join(rows)
        self.configfile.set(PERSIST_SECTION, name, rendered)
        # Stock used CXSAVE_CONFIG — fall back to SAVE_CONFIG for mainline Klipper
        try:
            self.gcode.run_script_from_command("SAVE_CONFIG")
        except Exception:
            try:
                self.gcode.run_script_from_command("CXSAVE_CONFIG")
            except Exception as exc:
                logger.warning("auto_addr: SAVE_CONFIG failed (%s) — "
                               "UID table persistence may not take effect "
                               "until next manual save", exc)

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
        # serial_485 handles HEAD prefixing and CRC trailer itself
        response = self._serial.cmd_send_data_with_response(wire, timeout, False)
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

    def _get_addr_table(self, dev_table_map: DevTableMap) -> None:
        self._dprintf("auto_addr: get_addr_table dev_type=%s",
                      name_for(dev_table_map.dev_type))
        for _try in range(MAX_GET_TIMES):
            for slot in dev_table_map.addr_manager_table:
                if slot.online != ONLINE_STATE_ONLINE:
                    self._comm_get_addr_table(slot.addr)
            online_n = sum(1 for s in dev_table_map.addr_manager_table
                           if s.online == ONLINE_STATE_ONLINE)
            if online_n == dev_table_map.size:
                return

    def _set_addr_table(self, dev_table_map: DevTableMap) -> None:
        self._dprintf("auto_addr: set_addr_table dev_type=%s",
                      name_for(dev_table_map.dev_type))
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
            if valid_n == mapped_cnt:
                return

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

    def _process_initial_set(self, eventtime: float) -> float:
        for t in self.dev_table_map_table:
            self._set_addr_table(t)
            self._get_addr_table(t)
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
        while True:
            if self.printer.is_shutdown():
                return self.reactor.NEVER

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
