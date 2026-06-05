# external_material.py — GPL-3.0 implementation of the CFS external-material
# (filament RFID) reader.
#
# Version: 1.0 — 2026-05-28
#
# Copyright (C) 2026  gitStoneLabs
# SPDX-License-Identifier: GPL-3.0-or-later
#
# This is a from-scratch GPL-3.0 implementation of Creality's
# `external_material_wrapper` module. The original was shipped as a small
# pure-Python file (62 lines) alongside the closed-source .so siblings; the
# logic was simple enough that Creality did not compile it. We have
# cleaned, documented, and bug-fixed it here for upstream Klipper use.
#
# What it does
# ============
# Reads filament spool RFID tags from a Creality CFS box's external-material
# port. When a sensor pin (typically the filament-presence switch on the
# CFS) triggers, queries the CFS over RS-485 for the 40-character RFID
# payload, parses vendor / color / material type fields out of it, and
# exposes them as Klipper status data for slicers / macros to consume.
#
# Protocol
# ========
# Frame format (over the existing `[serial_485 serial485]` transport):
#   ADDR(0x11) LEN(0x03) STATE(0xFF) CMD(0x02) [CRC handled by serial_485]
#
# Response payload bytes [5:-1] = ASCII representation of the RFID, 40 chars:
#   bytes 0..10  = vendor ID
#   bytes 11..17 = material type (e.g. "PLA   ", "PETG  ")
#   bytes 17..24 = color RGB (hex string like "FF8800 ")
#   bytes 24..40 = reserved / unique tag ID
#
# G-code surface:
#   EXTERNAL_MATERIAL                       Force a re-read of the RFID
#
# Status fields (for `{printer.external_material...}`):
#   vendor          string
#   color_value     string  (RGB hex)
#   material_type   string
#
# Install:
#   cp external_material.py ~/klipper/klippy/extras/external_material.py
#
# Config example:
#   [external_material]
#   not_pin: ^!ebb42:gpio11    # CFS not-present / filament-presence pin
#   addr:    0x11              # CFS external-material slot address

import logging

logger = logging.getLogger(__name__)


# Protocol constants
DEFAULT_ADDR = 0x11
CMD_READ_RFID = b"\x02"
STATE_REQUEST = b"\xff"
RFID_LENGTH = 40
RESPONSE_TIMEOUT_SEC = 0.5


class ExternalMaterial:
    """RFID filament-tag reader for a Creality CFS external-material slot."""

    def __init__(self, config):
        self.config = config
        self.name = config.get_name()

        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")

        # Config
        self.addr = config.getint("addr", DEFAULT_ADDR, minval=1, maxval=255)
        self.not_pin = config.get("not_pin", None)
        self.timeout = config.getfloat(
            "response_timeout", RESPONSE_TIMEOUT_SEC, above=0.05
        )

        # State
        self._serial_485 = None
        self._material_data = {
            "vendor": "",
            "color_value": "",
            "material_type": "",
            "raw_rfid": "",
            "last_read_ok": False,
        }

        # Wire button if pin given (auto-triggers an RFID read on insertion)
        if self.not_pin:
            try:
                buttons = self.printer.load_object(config, "buttons")
                buttons.register_buttons([self.not_pin], self._on_pin_change)
                logger.info(
                    "external_material: monitoring pin %s for RFID-read trigger",
                    self.not_pin
                )
            except Exception as exc:
                logger.warning(
                    "external_material: failed to register pin %s: %s",
                    self.not_pin, exc
                )
        else:
            logger.info(
                "external_material: no `not_pin` configured — "
                "RFID reads will only happen on explicit EXTERNAL_MATERIAL command"
            )

        # G-code
        self.gcode.register_command(
            "EXTERNAL_MATERIAL", self.cmd_external_material,
            desc="Force a read of the external-material RFID tag."
        )

        self.printer.register_event_handler("klippy:ready", self._on_ready)

    # ------------------------------------------------------------------

    def _on_ready(self):
        """Bind to the serial_485 transport once Klipper is up."""
        self._serial_485 = self.printer.lookup_object(
            "serial_485 serial485", default=None
        )
        if self._serial_485 is None:
            logger.warning(
                "external_material: [serial_485 serial485] not configured — "
                "RFID reads will return no-data"
            )

    def _on_pin_change(self, eventtime, state):
        """Pin handler: trigger a read on the rising edge (filament inserted)."""
        logger.info("external_material: pin event eventtime=%s state=%s",
                    eventtime, state)
        if state:
            # Schedule the read on the reactor — don't block the button handler
            self.reactor.register_callback(lambda et: self._do_read())

    # ------------------------------------------------------------------

    def _do_read(self):
        """Send the read-RFID command and parse the response."""
        if self._serial_485 is None:
            logger.warning("external_material: serial_485 unavailable")
            self._material_data["last_read_ok"] = False
            return False

        frame = (
            bytes([self.addr]) +
            bytes([1 + len(CMD_READ_RFID) + 1]) +   # state + cmd + crc
            STATE_REQUEST +
            CMD_READ_RFID
        )
        logger.debug("external_material: sending %s",
                     " ".join("0x%02x" % b for b in frame))

        response = self._serial_485.cmd_send_data_with_response(
            frame, self.timeout
        )
        if response is None:
            logger.warning("external_material: no response to RFID read")
            self._material_data["last_read_ok"] = False
            return False

        if len(response) < 6:
            logger.warning("external_material: truncated response (%d bytes)",
                           len(response))
            self._material_data["last_read_ok"] = False
            return False

        # Bytes 5..-1 are the RFID ASCII payload (minus trailing CRC).
        try:
            rfid = "".join(chr(b) for b in response[5:-1])
        except Exception as exc:
            logger.error("external_material: failed to decode RFID: %s", exc)
            self._material_data["last_read_ok"] = False
            return False

        if len(rfid) != RFID_LENGTH:
            logger.warning(
                "external_material: RFID payload length %d != expected %d "
                "(rfid=%r)", len(rfid), RFID_LENGTH, rfid
            )
            self._material_data["last_read_ok"] = False
            return False

        logger.info("external_material: read RFID %r", rfid)
        self._material_data["raw_rfid"] = rfid
        self._material_data["vendor"] = rfid[0:11].strip()
        self._material_data["material_type"] = rfid[11:17].strip()
        self._material_data["color_value"] = rfid[17:24].strip()
        self._material_data["last_read_ok"] = True
        return True

    # ------------------------------------------------------------------

    def cmd_external_material(self, gcmd):
        """G-code: force a re-read of the RFID."""
        ok = self._do_read()
        if ok:
            gcmd.respond_info(
                "EXTERNAL_MATERIAL: vendor=%s type=%s color=%s" % (
                    self._material_data["vendor"],
                    self._material_data["material_type"],
                    self._material_data["color_value"],
                )
            )
        else:
            gcmd.respond_info("EXTERNAL_MATERIAL: read failed (see klippy.log)")

    def get_status(self, eventtime=None):
        return dict(self._material_data)


def load_config(config):
    return ExternalMaterial(config)
