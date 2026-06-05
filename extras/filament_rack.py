"""
filament_rack.py — Stub replacement for filament_rack_wrapper.cpython-39.so

Replaces Creality's proprietary FilamentRackWrapper (~181 KB Cython
binary, no source published — GPL-3.0 violation).

What filament_rack_wrapper does
================================
RFID-based filament rack management. Reads filament spool RFID tags,
tracks remaining length, and orchestrates pre-print "flush" sequences
to clear the nozzle of leftover material from previous colors.

G-code surface (from strings):
    FILAMENT_RACK_FLUSH, FILAMENT_RACK_PRE_FLUSH, FILAMENT_RACK_MODIFY,
    FILAMENT_RACK_SAVE_FAN, FILAMENT_RACK_RESTORE_FAN,
    FILAMENT_RACK_SET_TEMP, FILAMENT_RUNOUT_FLUSH,
    BOX_GO_TO_EXTRUDE_POS, BOX_NOZZLE_CLEAN, SET_COOL_TEMP.

Side-effects in stock that this stub bypasses:
    - Sets `printer.gcode_macro PRINTER_PARAM` variable `hotend_temp`
      during pre-flush sequences.
    - Saves/restores fan PWM around purge operations.
    - Triggers nozzle-clean macro when material is being changed.

How to use this stub
====================
If you don't have a Creality filament rack with RFID readers, this stub
keeps Klipper booting and accepts all FILAMENT_RACK_* / BOX_NOZZLE_*
commands as no-ops. Custom slicer purge macros + a manual flush G-code
can replace the orchestration if you need pre-print purging.

Install
=======
    cp filament_rack.py ~/klipper/klippy/extras/filament_rack.py
    mv ~/klipper/klippy/extras/filament_rack_wrapper.cpython-39.so \\
       ~/klipper/klippy/extras/filament_rack_wrapper.cpython-39.so.ORIG

License: GPL-3.0
Author: gitstonelabs
"""

import logging

logger = logging.getLogger(__name__)

_FR_GCODE_COMMANDS = [
    "FILAMENT_RACK_FLUSH",
    "FILAMENT_RACK_PRE_FLUSH",
    "FILAMENT_RACK_MODIFY",
    "FILAMENT_RACK_SAVE_FAN",
    "FILAMENT_RACK_RESTORE_FAN",
    "FILAMENT_RACK_SET_TEMP",
    "FILAMENT_RUNOUT_FLUSH",
    "BOX_GO_TO_EXTRUDE_POS",
    "BOX_NOZZLE_CLEAN",
    "SET_COOL_TEMP",
]


class FilamentRackWrapperStub:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        self.name = config.get_name()

        # Generic config soak-up
        self._stub_config = {}
        for opt in config.get_prefix_options(""):
            try:
                self._stub_config[opt] = config.get(opt)
            except Exception:
                pass

        # Saved-fan state (so SAVE/RESTORE behave consistently)
        self._saved_fan_speed = None
        self._saved_hotend_temp = None
        self._rfid_data = {}

        # Optional input pin for RFID/runout sensor
        self.runout_pin = config.get("runout_pin", None)
        try:
            if self.runout_pin:
                buttons = self.printer.load_object(config, "buttons")
                buttons.register_buttons([self.runout_pin], self._button_handler)
        except Exception as exc:
            logger.warning(
                "filament_rack STUB: failed to wire runout_pin %s: %s",
                self.runout_pin, exc,
            )

        for cmd in _FR_GCODE_COMMANDS:
            self.gcode.register_command(
                cmd,
                self._make_stub(cmd),
                desc=f"{cmd} — stubbed (filament_rack_wrapper.so replaced)",
            )

        self.printer.register_event_handler("klippy:ready", self._on_ready)

        logger.info(
            "filament_rack: STUB loaded — %d G-code commands as no-ops.",
            len(_FR_GCODE_COMMANDS),
        )

    def _make_stub(self, cmd_name):
        def handler(gcmd):
            params = dict(gcmd.get_command_parameters())
            logger.info("filament_rack STUB: %s %s", cmd_name, params)
            gcmd.respond_info(
                f"{cmd_name}: stubbed (filament_rack_wrapper.so replaced)."
            )
        return handler

    def _button_handler(self, eventtime, state):
        logger.info(
            "filament_rack STUB: runout_pin event eventtime=%s state=%s",
            eventtime, state,
        )

    def _on_ready(self):
        logger.debug("filament_rack STUB: klippy:ready")

    # API surface

    def check_rfid_valid(self, *args, **kwargs):
        return True

    def blow(self, *args, **kwargs):
        return None

    def cmd_filament_rack(self, *args, **kwargs):
        return None

    def cmd_filament_rack_flush(self, *args, **kwargs):
        return None

    def cmd_filament_rack_modify(self, *args, **kwargs):
        return None

    def cmd_filament_rack_pre_flush(self, *args, **kwargs):
        return None

    def cmd_filament_rack_set_temp(self, *args, **kwargs):
        return None

    def get_status(self, eventtime=None):
        return {
            "stub": True,
            "saved_fan_speed": self._saved_fan_speed,
            "saved_hotend_temp": self._saved_hotend_temp,
            "rfid_data": dict(self._rfid_data),
            "comment": "filament_rack_wrapper.so replaced by stub",
        }


def load_config(config):
    return FilamentRackWrapperStub(config)
