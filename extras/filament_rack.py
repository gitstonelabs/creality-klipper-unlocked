# filament_rack.py — GPL-3.0 replacement for filament_rack_wrapper.cpython-39.so
#
# Version: 2.1 — 2026-06-29  (bare-call fidelity pass: H1/M1/M2 + stock flush)
# Version: 2.0 — 2026-06-29  (faithful port; supersedes the 1.x no-op stub)
# Version: 1.x — no-op stub (kept Klipper booting, no-op'd the macro surface)
#
# BARE-CALL CONTRACT (v2.1): stock LOAD_MATERIAL / QUIT_MATERIAL call the rack
# tokens with NO params, in order SAVE_FAN -> PRE_FLUSH -> SET_TEMP -> FLUSH ->
# RESTORE_FAN -> SET_COOL_TEMP (external-spool path; the [filament_rack]
# section, distinct from the CFS box-motor BOX_* path). There is NO upstream
# M109 on this path, so:
#   - SET_TEMP resolves the hotend target from the loaded material (never S0;
#     S0 is SET_COOL_TEMP's job). Non-blocking M104.
#   - PRE_FLUSH = literal M104 S140 + G0 E0.01 F60 + M400 (byte-confirmed).
#   - FLUSH owns the only real heat gate (M109 to the material target) before
#     a segmented 30mm purge to first/need_clean_length (66/63), model fan
#     on/off. INFERRED (no live external-spool capture yet); see the memory
#     [[project-filament-rack-port]] for the capture that would byte-confirm
#     the temp source / 30mm segment / feedrate / RUNOUT_FLUSH literals.
#   - SET_COOL_TEMP = M104 S0 (correct, runs last after the purge).
# Source: the cre-cython-mapper API contract + a 4-source bare-call workflow
# (LOAD_MATERIAL macro, .so decode, stock captures, box load-chain).
#
# Copyright (C) 2026  gitStoneLabs
# SPDX-License-Identifier: GPL-3.0-or-later
#
# Faithful, clean-room reimplementation of the FilamentRackWrapper +
# RemainMaterial classes Creality ships as the closed-source Cython binary
# `extras/filament_rack_wrapper.cpython-39.so` (~181 KB) on Hi / K1 / K2
# firmware. Creality has not published the source under GPL-3.0 Section 6
# (ongoing ticket #20260518752975).
#
# PROVENANCE / clean-room basis
# =============================
# The public method surface (24 methods / 2 classes, names + arg order) is
# taken from the reverse-engineered API contract
# `reverse-engineering/agent-findings/filament_rack_wrapper.cython-api.md`
# (cre-cython-mapper, byte-sourced from the blob's PyMethodDef + argname
# arrays). The DATA this module reads/writes is the device's own public,
# non-copyrightable JSON + config (the slot metadata, the slicer material
# database, the per-Tn arrays) — schemas observed directly on the device,
# not lifted from the binary. No decompiled algorithm is reproduced here:
# the one piece that IS the binary's private logic — the RS-485 `send_data`
# frame template — is NOT implemented (it is a documented no-op pending a
# clean protocol capture, and it rides the open serial_485 transport which
# is a separate module).
#
# WHAT IS LIVE vs STAGED on this build
# ====================================
#   LIVE (built + schema-verified against the device JSON):
#     - loads tn_data.json + material_modify_info.json + material_box_info.json
#     - get_status() exposes per-Tn slot metadata for the touchscreen panel
#     - FILAMENT_RACK_MODIFY writes slot metadata back to the JSON (the panel
#       "edit material" persistence — the fix for grey-when-empty / stale slot)
#     - RemainMaterial persistence (remaining filament length)
#     - get_material_target_temp/speed/material_type from material_database.json
#     - fan save/restore, SET_COOL_TEMP, FILAMENT_RACK_SET_TEMP (gcode emit)
#   STAGED (faithful gcode, but MOVES/HEATS the machine — validate supervised):
#     - FILAMENT_RACK_PRE_FLUSH / FILAMENT_RACK_FLUSH / FILAMENT_RUNOUT_FLUSH
#     - quickly_wait_heating (M104 + heater convergence wait)
#   DEFERRED (bus-gated + needs a protocol capture):
#     - send_data() — the RS-485 frame to the rack MCU. No-op + log only.
#       The exact frame bytes are needs-capture; this module never fabricates
#       a frame. See the open serial_485 transport (separate module).
#
#   The exact get_status() dict key SET the touchscreen reads is the one item
#   that still needs a live-panel / stock-get_status capture to pin down 100%.
#   This build exposes the per-Tn arrays from tn_data.json (vender / remain_len
#   / color_value / material_type / change_color_num) plus a flat "rack" view,
#   which is the data the stock .so demonstrably sourced from the same file.
#   Confirm/adjust the key spelling against a live panel when the CFS is next
#   connected (CFS is offline during driving by the operator's practice).
#
# CRITICAL: this module must NEVER register the BOX_-prefixed tokens
# (BOX_GO_TO_EXTRUDE_POS / BOX_NOZZLE_CLEAN). box.py ([box]) OWNS those and
# [filament_rack] loads BEFORE [box]; registering them here makes box.py's
# registration skip-guard drop its real handlers (a silent choreography
# break). filament_rack only INVOKES them via run_script. The assert below
# enforces this.
#
# License: GPL-3.0-or-later
# Author: gitStoneLabs

import json
import logging
import os

logger = logging.getLogger(__name__)

# Default base dir for the rack JSON state (config knob: base_dir).
DEFAULT_BASE_DIR = "/mnt/UDISK/creality/userdata/box"

TN_DATA_FILE = "tn_data.json"
MATERIAL_MODIFY_INFO_FILE = "material_modify_info.json"
MATERIAL_BOX_INFO_FILE = "material_box_info.json"
MATERIAL_DATABASE_FILE = "material_database.json"

# Tool/box ids, in slot order, as used in the device JSON.
BOX_IDS = ("T1", "T2", "T3", "T4")
SLOTS_PER_BOX = 4

# G-code COMMAND tokens this class registers. Confirmed from the contract
# (filament_rack_wrapper.cython-api.md §1). NOTE: MATERIAL_TYPE / COLOR_VALUE /
# VENDER are PARAMETERS of FILAMENT_RACK_MODIFY, not standalone commands;
# BOX_GO_TO_EXTRUDE_POS / BOX_NOZZLE_CLEAN are INVOKED, not registered here.
_FR_GCODE_COMMANDS = [
    "FILAMENT_RACK",
    "FILAMENT_RACK_SET_TEMP",
    "FILAMENT_RACK_MODIFY",
    "FILAMENT_RACK_FLUSH",
    "FILAMENT_RACK_PRE_FLUSH",
    "FILAMENT_RACK_SAVE_FAN",
    "FILAMENT_RACK_RESTORE_FAN",
    "FILAMENT_RUNOUT_FLUSH",
    "SET_COOL_TEMP",
]

assert not any(c.startswith("BOX_") for c in _FR_GCODE_COMMANDS), \
    "filament_rack must not register BOX_-prefixed commands (box.py owns them)"


def _atomic_write_json(path, obj):
    """Write JSON to path via a temp file + rename (crash-safe)."""
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(obj, fh, indent=2)
    os.replace(tmp, path)


def _load_json(path, default):
    try:
        with open(path) as fh:
            return json.load(fh)
    except FileNotFoundError:
        return default
    except Exception as exc:  # corrupt JSON, permissions, etc.
        logger.warning("filament_rack: failed to load %s: %s", path, exc)
        return default


# ---------------------------------------------------------------------------
# RemainMaterial — remaining-filament-length JSON persistence helper
# ---------------------------------------------------------------------------

class RemainMaterial:
    """Persists remaining material length / clean lengths to the box JSON.

    Contract (filament_rack_wrapper.cython-api.md §2.2):
        __init__(self, config); init(self, arg); save(self, color, type)
    The exact length-field schema in the binary is needs-capture; this port
    persists into tn_data.json's `remain_material` object (observed on the
    device) plus the contract-named length fields it tracks. No binary
    algorithm is reproduced — this is plain JSON read/modify/write.
    """

    def __init__(self, config):
        self.printer = config.get_printer()
        self.base_dir = config.get("base_dir", DEFAULT_BASE_DIR)
        self.tn_data_path = os.path.join(self.base_dir, TN_DATA_FILE)
        # Contract-named running lengths (default 0; values needs-capture).
        self.remain_length = 0.0
        self.extrude_length = 0.0
        self.first_clean_length = config.getfloat("first_clean_length", 0.0)
        self.need_clean_length = config.getfloat("need_clean_length", 0.0)

    def init(self, arg=None):
        """Ensure the base dir exists so a later save() cannot fail on path."""
        try:
            os.makedirs(self.base_dir, exist_ok=True)
        except Exception as exc:
            logger.warning("filament_rack RemainMaterial: makedirs %s: %s",
                           self.base_dir, exc)
        return None

    def save(self, color, type):
        """Persist the current remaining-material color/type into tn_data.json.

        Faithful to the observed `remain_material: {color, type}` schema. The
        binary also writes remain_length/extrude_length/first_clean_length/
        need_clean_length (schema needs-capture); we attach them under
        `remain_material` so nothing is lost and the panel/box can read them.
        """
        data = _load_json(self.tn_data_path, {})
        if not isinstance(data, dict):
            data = {}
        rm = data.get("remain_material")
        if not isinstance(rm, dict):
            rm = {}
        rm["color"] = "" if color is None else str(color)
        rm["type"] = "" if type is None else str(type)
        # Contract-named length fields (kept alongside; harmless extras).
        rm["remain_length"] = self.remain_length
        rm["extrude_length"] = self.extrude_length
        rm["first_clean_length"] = self.first_clean_length
        rm["need_clean_length"] = self.need_clean_length
        data["remain_material"] = rm
        try:
            _atomic_write_json(self.tn_data_path, data)
        except Exception as exc:
            logger.warning("filament_rack RemainMaterial: save failed: %s", exc)
        return None


# ---------------------------------------------------------------------------
# FilamentRackWrapper — the [filament_rack] Klipper object
# ---------------------------------------------------------------------------

class FilamentRackWrapper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.name = config.get_name()

        # --- config knobs (names confirmed from the contract §1) ----------
        self.base_dir = config.get("base_dir", DEFAULT_BASE_DIR)
        self.first_clean_length = config.getfloat("first_clean_length", 66.0)
        self.need_clean_length = config.getfloat("need_clean_length", 63.0)
        self.flush_fixed_time = config.getfloat("flush_fixed_time", 0.0)
        self.flush_model_fan_value = config.getfloat(
            "flush_model_fan_value", 0.0, minval=0.0, maxval=255.0)
        self.flush_cooling_model_fan_value = config.getfloat(
            "flush_cooling_model_fan_value", 0.0, minval=0.0, maxval=255.0)
        # Runout/notch sensor pin. The binary's config key is `not_pin`;
        # accept the stub's `runout_pin` too for backward compatibility.
        self.runout_pin = config.get("not_pin", None) \
            or config.get("runout_pin", None)

        # --- JSON paths ---------------------------------------------------
        self.tn_data_path = os.path.join(self.base_dir, TN_DATA_FILE)
        self.modify_info_path = os.path.join(
            self.base_dir, MATERIAL_MODIFY_INFO_FILE)
        self.box_info_path = os.path.join(self.base_dir, MATERIAL_BOX_INFO_FILE)
        self.database_path = os.path.join(self.base_dir, MATERIAL_DATABASE_FILE)

        # --- in-memory state ---------------------------------------------
        self.tn_data = _load_json(self.tn_data_path, self._empty_tn_data())
        self.modify_info = _load_json(self.modify_info_path, {})
        self.box_info = _load_json(self.box_info_path, {})
        self._material_db = self._index_material_db()

        # Fan / temperature snapshot state (save/restore around purges).
        self._saved_fan_speed = None
        self._saved_hotend_temp = None
        self._can_get_filament = False
        # First external-spool load uses first_clean_length; later loads use
        # need_clean_length (stock external-spool segmented-clean behavior).
        self._first_load = True
        # Fallback hotend target when no spool material resolves (stock uses
        # the box Tn_extrude_temp = 220; [box] is a different section, so this
        # is a [filament_rack] knob defaulting to the same 220).
        self.default_temp = config.getfloat("default_temp", 220.0,
                                             minval=0.0, maxval=350.0)

        self.remain_material = RemainMaterial(config)
        self.remain_material.init()

        # --- dependent objects (bound at klippy:ready) -------------------
        self.serial_485 = None
        self.motor_control = None
        self.toolhead = None
        self.extruder = None
        self.print_stats = None

        # --- optional runout button --------------------------------------
        try:
            if self.runout_pin:
                buttons = self.printer.load_object(config, "buttons")
                buttons.register_buttons(
                    [self.runout_pin], self._button_handler)
        except Exception as exc:
            logger.warning(
                "filament_rack: failed to wire runout pin %s: %s",
                self.runout_pin, exc)

        # --- G-code commands ---------------------------------------------
        self._register_commands()

        self.printer.register_event_handler("klippy:ready", self._on_ready)

        logger.info(
            "filament_rack: faithful port loaded (base_dir=%s, %d material-db "
            "entries, %d G-code commands).",
            self.base_dir, len(self._material_db), len(_FR_GCODE_COMMANDS))

    # --- helpers: state shape --------------------------------------------

    @staticmethod
    def _empty_tn_data():
        empty_box = {
            "vender": ["-1"] * SLOTS_PER_BOX,
            "remain_len": ["-1"] * SLOTS_PER_BOX,
            "color_value": ["-1"] * SLOTS_PER_BOX,
            "material_type": ["-1"] * SLOTS_PER_BOX,
            "change_color_num": ["-1"] * SLOTS_PER_BOX,
        }
        return {
            "remain_material": {"color": "", "type": ""},
            "base_data": {b: json.loads(json.dumps(empty_box)) for b in BOX_IDS},
            "enable": 1,
        }

    def _index_material_db(self):
        """Index material_database.json by base.id for O(1) per-spool lookup."""
        db = _load_json(self.database_path, {})
        index = {}
        try:
            entries = db.get("result", {}).get("list", [])
            for entry in entries:
                base = entry.get("base", {}) or {}
                key = base.get("id")
                if key:
                    index[str(key)] = entry
        except Exception as exc:
            logger.warning("filament_rack: material db index failed: %s", exc)
        return index

    def _db_entry_for(self, filament_id):
        """Look up a material_database entry by filamentId, tolerating
        leading-zero formatting differences (panel '001001' vs db '01001')."""
        if filament_id is None:
            return None
        key = str(filament_id)
        entry = self._material_db.get(key)
        if entry is not None:
            return entry
        # Tolerant match: compare with leading zeros stripped.
        stripped = key.lstrip("0")
        for db_key, db_entry in self._material_db.items():
            if db_key.lstrip("0") == stripped:
                return db_entry
        return None

    # --- lifecycle --------------------------------------------------------

    def _register_commands(self):
        descs = {
            "FILAMENT_RACK": "Report/refresh filament rack state.",
            "FILAMENT_RACK_SET_TEMP": "Set hotend temp for the rack material.",
            "FILAMENT_RACK_MODIFY": "Edit a slot's material metadata "
                                    "(MATERIAL_TYPE/COLOR_VALUE/VENDER).",
            "FILAMENT_RACK_FLUSH": "Purge the nozzle of the previous color.",
            "FILAMENT_RACK_PRE_FLUSH": "Pre-heat + prepare for a color flush.",
            "FILAMENT_RACK_SAVE_FAN": "Snapshot the part fan speed.",
            "FILAMENT_RACK_RESTORE_FAN": "Restore the snapshotted fan speed.",
            "FILAMENT_RUNOUT_FLUSH": "Flush after a filament-runout reload.",
            "SET_COOL_TEMP": "Set a cool-down hotend target.",
        }
        handlers = {
            "FILAMENT_RACK": self.cmd_filament_rack,
            "FILAMENT_RACK_SET_TEMP": self.cmd_filament_rack_set_temp,
            "FILAMENT_RACK_MODIFY": self.cmd_filament_rack_modify,
            "FILAMENT_RACK_FLUSH": self.cmd_filament_rack_flush,
            "FILAMENT_RACK_PRE_FLUSH": self.cmd_filament_rack_pre_flush,
            "FILAMENT_RACK_SAVE_FAN": self.cmd_save_fan,
            "FILAMENT_RACK_RESTORE_FAN": self.cmd_restore_fan,
            "FILAMENT_RUNOUT_FLUSH": self.cmd_filament_runout_flush,
            "SET_COOL_TEMP": self.cmd_set_cool_temp,
        }
        for cmd in _FR_GCODE_COMMANDS:
            self.gcode.register_command(
                cmd, handlers[cmd], desc=descs[cmd])

    def _on_ready(self):
        self.find_objs()

    def find_objs(self, arg=None):
        """Bind dependent Klipper objects after klippy:ready (no I/O here)."""
        self.serial_485 = self.printer.lookup_object(
            "serial_485 serial485", default=None)
        self.motor_control = self.printer.lookup_object(
            "motor_control", default=None)
        self.toolhead = self.printer.lookup_object("toolhead", default=None)
        self.extruder = self.printer.lookup_object("extruder", default=None)
        self.print_stats = self.printer.lookup_object(
            "print_stats", default=None)
        return None

    def _button_handler(self, eventtime, state):
        """Runout/notch pin event. Arity matches buttons.register_buttons
        callback(eventtime, state). Logged; the runout flush is operator/
        macro-driven (FILAMENT_RUNOUT_FLUSH), not auto-fired here."""
        logger.info("filament_rack: runout pin event t=%s state=%s",
                    eventtime, state)

    # --- RFID (validity rule needs-capture; safe defaults) ---------------

    def check_rfid_valid(self, rfid):
        """The binary's rule is `rfid[..] is error` (needs-capture). Default
        to valid for a non-empty, non-error tag; this never blocks a load."""
        if rfid in (None, "", "-1"):
            return False
        if isinstance(rfid, str) and rfid.lower() in ("error", "err"):
            return False
        return True

    def enable_get_filament(self, arg=None):
        self._can_get_filament = bool(arg) if arg is not None else True
        return None

    # --- per-spool material-database lookups -----------------------------

    def get_material_target_temp(self, type):
        """Nozzle temperature for a filamentId, from material_database.json."""
        entry = self._db_entry_for(type)
        if entry is not None:
            kv = entry.get("kvParam", {}) or {}
            val = kv.get("nozzle_temperature")
            if val not in (None, "", "nil"):
                try:
                    return int(float(val))
                except (TypeError, ValueError):
                    pass
        return 0

    def get_material_target_speed(self, type):
        """Max volumetric speed for a filamentId, from material_database.json."""
        entry = self._db_entry_for(type)
        if entry is not None:
            kv = entry.get("kvParam", {}) or {}
            val = kv.get("filament_max_volumetric_speed") \
                or kv.get("max_volumetric_speed")
            if val not in (None, "", "nil"):
                try:
                    return float(val)
                except (TypeError, ValueError):
                    pass
        return 0.0

    def get_material_target_material_type(self, type):
        """Material type string (note the verbatim misspelled DB key)."""
        entry = self._db_entry_for(type)
        if entry is not None:
            base = entry.get("base", {}) or {}
            # The DB key is misspelled `meterialType` — ported verbatim.
            return base.get("meterialType") or base.get("materialType") or ""
        return ""

    # --- current material + macro-var helpers ----------------------------

    def _current_material_id(self):
        """The filamentId of the material currently being loaded. For the
        external-spool path this is the rack material; fall back to the
        remaining-material record. Used by bare SET_TEMP / FLUSH to source
        the hotend target the way the stock .so does (no gcode param)."""
        rack = self.modify_info.get("rackMaterial", {}) \
            if isinstance(self.modify_info, dict) else {}
        mid = rack.get("filamentId")
        if mid:
            return mid
        rm = self.tn_data.get("remain_material", {})
        return rm.get("type")

    def _material_target_temp(self):
        """Resolve the load target temp: loaded-material nozzle_temperature,
        else the configured default (stock Tn_extrude_temp = 220)."""
        t = self.get_material_target_temp(self._current_material_id())
        if not t:
            t = int(self.default_temp)
        return int(t)

    def _set_hotend_var(self, temp):
        """Mirror stock's SET_GCODE_VARIABLE MACRO=PRINTER_PARAM
        VARIABLE=hotend_temp. Guarded so a printer without the PRINTER_PARAM
        macro (non-Hi) does not error."""
        try:
            self.gcode.run_script_from_command(
                "SET_GCODE_VARIABLE MACRO=PRINTER_PARAM "
                "VARIABLE=hotend_temp VALUE=%d" % int(temp))
        except Exception as exc:
            logger.debug("filament_rack: PRINTER_PARAM hotend_temp skip: %s",
                         exc)

    # --- heating ----------------------------------------------------------

    def quickly_wait_heating(self, set_temp):
        """Set the hotend target and wait for convergence (stock issues M104
        then blocks on convergence).

        Uses the Klipper-idiomatic heaters.set_temperature(wait=True), whose
        wait loops on heater.check_busy() (Klipper's own convergence test),
        reports M105 progress, and is abortable via the breakheater webhook.
        This replaces a hand-rolled loop that could hold the gcode mutex up to
        300s on a non-converging heater (reviewer M2). Only reachable from a
        gcode-command path, never at load.
        """
        try:
            set_temp = float(set_temp)
        except (TypeError, ValueError):
            return None
        if set_temp <= 0 or self.extruder is None:
            self.gcode.run_script_from_command("M104 S%d" % int(set_temp))
            return None
        pheaters = self.printer.lookup_object("heaters", default=None)
        if pheaters is None:
            self.gcode.run_script_from_command("M104 S%d" % int(set_temp))
            return None
        heater = self.extruder.get_heater()
        pheaters.set_temperature(heater, set_temp, wait=True)
        return None

    def blow(self, arg=None):
        """Pulse the part fan (purge debris). Faithful gcode emit."""
        value = self.flush_model_fan_value
        try:
            if arg is not None:
                value = float(arg)
        except (TypeError, ValueError):
            pass
        self.gcode.run_script_from_command(
            "SET_PIN PIN=fan0 VALUE=%.2f" % (value,))
        return None

    # --- fan save / restore ----------------------------------------------

    def _current_fan_value(self):
        pin = self.printer.lookup_object("output_pin fan0", default=None)
        if pin is None:
            return None
        try:
            return pin.get_status(self.reactor.monotonic()).get("value")
        except Exception:
            return None

    def cmd_save_fan(self, gcmd):
        self._saved_fan_speed = self._current_fan_value()
        gcmd.respond_info("FILAMENT_RACK_SAVE_FAN: saved fan0=%s"
                          % (self._saved_fan_speed,))

    def cmd_restore_fan(self, gcmd):
        if self._saved_fan_speed is None:
            gcmd.respond_info("FILAMENT_RACK_RESTORE_FAN: nothing saved")
            return
        self.gcode.run_script_from_command(
            "SET_PIN PIN=fan0 VALUE=%.2f" % (float(self._saved_fan_speed),))
        gcmd.respond_info("FILAMENT_RACK_RESTORE_FAN: restored fan0=%s"
                          % (self._saved_fan_speed,))

    # --- G-code: status / temp -------------------------------------------

    def cmd_filament_rack(self, gcmd):
        """FILAMENT_RACK — report current rack/slot state (read-only)."""
        rm = self.tn_data.get("remain_material", {})
        gcmd.respond_info(
            "FILAMENT_RACK: enable=%s remain_material=%s/%s"
            % (self.tn_data.get("enable"),
               rm.get("type", ""), rm.get("color", "")))

    def cmd_filament_rack_set_temp(self, gcmd):
        """FILAMENT_RACK_SET_TEMP [S<temp>] — set the hotend target.

        Stock (cmd_filament_rack_set_temp) emits a NON-blocking 'M104 S<t>'
        where t is the loaded material's nozzle_temperature; the blocking heat
        gate happens later in FILAMENT_RACK_FLUSH. A bare call (the stock
        LOAD_MATERIAL path calls this with no params) MUST resolve t from the
        loaded material, never 0 (reviewer H1: a bare->S0 cooled the nozzle
        right before the 63mm purge = a cold-extrude jam; there is no upstream
        M109 on the external-spool path). S0 belongs only to SET_COOL_TEMP.
        """
        temp = gcmd.get_float("S", None)
        if temp is None:
            fid = gcmd.get("MATERIAL_TYPE", None) or gcmd.get("TYPE", None)
            temp = self.get_material_target_temp(fid) if fid else None
            if not temp:
                temp = self._material_target_temp()
        temp = int(temp)
        self.gcode.run_script_from_command("M104 S%d" % temp)
        self._set_hotend_var(temp)
        gcmd.respond_info("FILAMENT_RACK_SET_TEMP: M104 S%d" % temp)

    def cmd_set_cool_temp(self, gcmd):
        """SET_COOL_TEMP — turn the hotend off (stock emits the literal
        'M104 S0' + sets PRINTER_PARAM hotend_temp=0). This is the ONLY token
        that legitimately emits S0, and it runs LAST in LOAD_MATERIAL /
        QUIT_MATERIAL (after the purge), so cooling there is correct."""
        temp = int(gcmd.get_float("S", 0.0))
        self.gcode.run_script_from_command("M104 S%d" % temp)
        self._set_hotend_var(temp)
        gcmd.respond_info("SET_COOL_TEMP: M104 S%d" % temp)

    # --- G-code: the panel metadata writer (THE key panel fix) -----------

    def cmd_filament_rack_modify(self, gcmd):
        """FILAMENT_RACK_MODIFY — edit a slot's material metadata.

        Observed stock call: `FILAMENT_RACK_MODIFY COLOR_VALUE=0FFFFFF
        MATERIAL_TYPE=001001`. Params (exact set needs-capture; superset
        accepted): ADDR/NUM/TN box selector, SLOT index, MATERIAL_TYPE
        (filamentId), COLOR_VALUE, VENDER. Updates tn_data.json (the per-Tn
        arrays the panel reads) + material_modify_info.json, and persists.
        """
        box_id = self._resolve_box_id(gcmd)
        slot = gcmd.get_int("SLOT", 0, minval=0, maxval=SLOTS_PER_BOX - 1)
        material_type = gcmd.get("MATERIAL_TYPE", None)
        color_value = gcmd.get("COLOR_VALUE", None)
        vender = gcmd.get("VENDER", None)
        remain_len = gcmd.get("REMAIN_LEN", None)

        base_data = self.tn_data.setdefault("base_data", {})
        box = base_data.setdefault(box_id, self._empty_tn_data()
                                   ["base_data"]["T1"])
        for field, value in (
            ("material_type", material_type),
            ("color_value", color_value),
            ("vender", vender),
            ("remain_len", remain_len),
        ):
            if value is None:
                continue
            arr = box.setdefault(field, ["-1"] * SLOTS_PER_BOX)
            while len(arr) <= slot:
                arr.append("-1")
            arr[slot] = str(value)

        self._persist_tn_data()
        self._mirror_modify_info(box_id, slot, material_type, color_value,
                                 vender, remain_len)

        gcmd.respond_info(
            "FILAMENT_RACK_MODIFY: %s slot %d -> type=%s color=%s vender=%s"
            % (box_id, slot, material_type, color_value, vender))

    def _resolve_box_id(self, gcmd):
        """Map a box selector param to a Tn id (default T1, this Hi's box)."""
        tn = gcmd.get("TN", None) or gcmd.get("BOX", None)
        if tn:
            tn = str(tn).upper()
            if not tn.startswith("T"):
                tn = "T" + tn
            if tn in BOX_IDS:
                return tn
        num = gcmd.get_int("ADDR", None) if gcmd.get("ADDR", None) else None
        if num is None:
            num = gcmd.get_int("NUM", None) if gcmd.get("NUM", None) else None
        if num and 1 <= num <= len(BOX_IDS):
            return BOX_IDS[num - 1]
        return "T1"

    def _persist_tn_data(self):
        try:
            _atomic_write_json(self.tn_data_path, self.tn_data)
        except Exception as exc:
            logger.warning("filament_rack: tn_data persist failed: %s", exc)

    def _mirror_modify_info(self, box_id, slot, material_type, color_value,
                            vender, remain_len):
        """Mirror an edit into material_modify_info.json (the panel's editable
        per-slot record), preserving its observed schema."""
        info = self.modify_info
        if not isinstance(info, dict):
            return
        materials = info.get("Material")
        if not isinstance(materials, list):
            return
        for box in materials:
            if box.get("boxID") != box_id:
                continue
            slots = box.get("list")
            if not isinstance(slots, list) or slot >= len(slots):
                return
            rec = slots[slot]
            if material_type is not None:
                rec["filamentId"] = str(material_type)
            if color_value is not None:
                cv = str(color_value)
                rec["color"] = cv if cv.startswith("#") else "#" + cv
            if vender is not None:
                rec["brand"] = str(vender)
            if remain_len is not None:
                rec["remainLen"] = str(remain_len)
            rec["editStatus"] = 1
            break
        try:
            _atomic_write_json(self.modify_info_path, info)
        except Exception as exc:
            logger.warning("filament_rack: modify_info persist failed: %s", exc)

    # --- G-code: flush sequences (STAGED — move/heat the machine) ---------

    def cmd_filament_rack_pre_flush(self, gcmd):
        """FILAMENT_RACK_PRE_FLUSH — stock preheat + nominal prime.

        STAGED (heats + a tiny extrude; supervised-validate). Stock (byte-
        confirmed from the .so literal pool) emits exactly: M104 S140 (a
        hardcoded low preheat, NOT material/config-derived), G0 E0.01 F60 (a
        nominal prime / flow-check), M400. M83 guards the prime as a relative
        move, the context stock's segmented E design assumes. It intentionally
        does NOT purge (reviewer M1: the prior stub no-op'd this).
        """
        self.gcode.run_script_from_command("M104 S140")
        # The relative-extrude prime is wrapped so the caller's extrude mode is
        # restored (stock manages/restores the mode via G90/G91; we do the same
        # net effect with the idiomatic save/restore so a standalone call does
        # not leak M83). RESTORE_GCODE_STATE without MOVE=1 does not move.
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=_fr_preflush")
        self.gcode.run_script_from_command("M83")
        self.gcode.run_script_from_command("G0 E0.01 F60")
        self.gcode.run_script_from_command("M400")
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=_fr_preflush")
        gcmd.respond_info("FILAMENT_RACK_PRE_FLUSH: preheat 140 + prime")

    def cmd_filament_rack_flush(self, gcmd):
        """FILAMENT_RACK_FLUSH [E<len>] [F<feed>] — purge the old color.

        STAGED (heats + extrudes; supervised-validate). This handler owns the
        only real heat gate on the external-spool LOAD_MATERIAL path (there is
        no upstream M109), so it M109-waits to the loaded-material target
        before any extrude. Stock segments the external clean length
        (first_clean_length=66 on the first load, need_clean_length=63 after)
        into 30mm G0 E moves at the rack feed (~360 mm/min), with the model
        fan on during and off after. INFERRED from the .so decode + config
        (no live external-spool capture exists yet to byte-confirm the temp
        source / fan scaling / 30mm segment / feedrate).
        """
        target = self._material_target_temp()
        clean_len = gcmd.get_float(
            "E", self.first_clean_length if self._first_load
            else self.need_clean_length, minval=0.0, maxval=300.0)
        feed = gcmd.get_float("F", 360.0, above=0.0)
        # Heat gate: guarantee the nozzle is at temp before extruding.
        self.gcode.run_script_from_command("M109 S%d" % target)
        # Model fan on during the purge.
        self.gcode.run_script_from_command(
            "SET_PIN PIN=fan0 VALUE=%.2f" % (self.flush_model_fan_value / 255.0,))
        # Segmented relative purge (stock emits 30mm G0 E chunks). Wrapped so
        # the caller's extrude mode is restored (no standalone-call M83 leak).
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=_fr_flush")
        self.gcode.run_script_from_command("M83")
        remaining = clean_len
        while remaining > 1e-6:
            seg = 30.0 if remaining > 30.0 else remaining
            self.gcode.run_script_from_command("G0 E%.2f F%.2f" % (seg, feed))
            self.gcode.run_script_from_command("M400")
            remaining -= seg
        self.gcode.run_script_from_command("RESTORE_GCODE_STATE NAME=_fr_flush")
        self.gcode.run_script_from_command("SET_PIN PIN=fan0 VALUE=0.0")
        self._first_load = False
        gcmd.respond_info("FILAMENT_RACK_FLUSH: purged %.1fmm at %dC"
                          % (clean_len, target))

    def cmd_filament_runout_flush(self, gcmd):
        """FILAMENT_RUNOUT_FLUSH — purge after a filament-runout reload.

        STAGED + INFERRED. The stock handler (pw 0x0dfe8) is NOT byte-decoded;
        until a runout capture confirms its literals, this mirrors
        FILAMENT_RACK_FLUSH (heat gate to the loaded-material target, model fan,
        need_clean_length purge in 30mm segments). CAPTURE TO CONFIRM: trigger
        a runout on stock and grep klippy.log for the FILAMENT_RUNOUT_FLUSH
        narration + its M104/M109/G0 E lines.
        """
        target = self._material_target_temp()
        clean_len = gcmd.get_float("E", self.need_clean_length,
                                   minval=0.0, maxval=300.0)
        feed = gcmd.get_float("F", 360.0, above=0.0)
        self.gcode.run_script_from_command("M109 S%d" % target)
        self.gcode.run_script_from_command(
            "SET_PIN PIN=fan0 VALUE=%.2f" % (self.flush_model_fan_value / 255.0,))
        self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=_fr_runout")
        self.gcode.run_script_from_command("M83")
        remaining = clean_len
        while remaining > 1e-6:
            seg = 30.0 if remaining > 30.0 else remaining
            self.gcode.run_script_from_command("G0 E%.2f F%.2f" % (seg, feed))
            self.gcode.run_script_from_command("M400")
            remaining -= seg
        self.gcode.run_script_from_command(
            "RESTORE_GCODE_STATE NAME=_fr_runout")
        self.gcode.run_script_from_command("SET_PIN PIN=fan0 VALUE=0.0")
        gcmd.respond_info("FILAMENT_RUNOUT_FLUSH: purged %.1fmm at %dC"
                          % (clean_len, target))

    # --- DEFERRED: the RS-485 frame to the rack MCU ----------------------

    def send_data(self, eventtime):
        """DEFERRED (bus-gated + needs a protocol capture).

        The binary builds an RS-485 frame string and hands it to
        [serial_485 serial485].cmd_send_data_with_response. The exact frame
        bytes are needs-capture (Cython const tuple), and the open serial_485
        transport timing is separately checkpointed. This port NEVER
        fabricates a frame. No reactor timer is registered, so there is no
        blocking I/O on the reactor thread (boot-safe by construction).
        """
        return None

    # --- Klipper status object -------------------------------------------

    def get_status(self, eventtime=None):
        """Per-slot material state for the touchscreen panel.

        Sourced from tn_data.json (the same file the stock .so read) plus the
        editable rack record. The exact key SET the panel consumes is the one
        remaining needs-capture item (confirm against a live panel when the
        CFS is connected); this exposes the data under its on-disk names so a
        consumer reading material_type/color_value/vender/remain_len resolves.
        """
        base_data = self.tn_data.get("base_data", {})
        rack = self.modify_info.get("rackMaterial", {}) \
            if isinstance(self.modify_info, dict) else {}
        box_state = "disconnect"
        try:
            box_state = self.box_info.get("Material", {}).get("state",
                                                              "disconnect")
        except Exception:
            pass
        return {
            "enable": self.tn_data.get("enable", 0),
            "state": box_state,
            "base_data": base_data,
            "remain_material": self.tn_data.get("remain_material", {}),
            "rack_material": rack,
            "saved_fan_speed": self._saved_fan_speed,
        }


def load_config(config):
    return FilamentRackWrapper(config)
