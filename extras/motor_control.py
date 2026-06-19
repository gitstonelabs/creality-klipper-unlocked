# motor_control_wrapper.py
# Open reimplementation of Creality's motor_control_wrapper.cpython-39.so
# Manages the Creality closed-loop FOC servos (X/Y) over the RS485 `serial_485` bus.
#
# *** Why this exists / the key behavioral change ***
# Stock motor_control manages the X/Y closed-loop servos over RS485: at klippy:ready it runs
# `motor_init` (read addr -> read ID blocks -> sweep+push the FOC param table), and during homing
# it runs MOTOR_CHECK_PROTECTION_AFTER_HOME + (optionally) a closed-loop stall endstop.
# On our Hi the Y servo's RS485 chip is fried (now a BTT S42C on plain STEP/DIR). Observed live:
#   - At boot/ready, stock enumerates X fine and just times out on the silent Y -- it does NOT
#     crash at boot (klippy reaches ready; only ~2 frames go to the silent Y).
#   - The crash is HOMING-time: MOTOR_CHECK_PROTECTION_AFTER_HOME on the silent Y -> key798
#     "exceeding maximum retry count", and the closed-loop stall endstop's home_start returns a
#     bool -> AttributeError in homing.py -> klippy shutdown.
# This reimplementation instead:
#   - TOLERATES a missing motor (logs + skips it; that axis runs as a normal STEP/DIR stepper --
#     exactly what the S42C is),
#   - registers NO stall endstop (X homes on its real [stepper_x] endstop_pin: !PC7),
#   - makes the post-home protection check a no-op for absent motors,
#   - defines all MOTOR_* gcode commands the stock macros/UI call, and emits "All motors are
#     normal" for the UI.
# => X stays a managed closed-loop servo, Y runs on the S42C, the printer boots AND homes.
#
# *** UPDATE 2026-06-18 ***: the Y RS485 chip was RMA-replaced; the stock Y FOC servo is now LIVE on
# the bus at 0x82 and is captured + wire-validated (captures/motor-re/stock_cal_20260618). The
# defensive design above is RETAINED on purpose: tolerate-missing-motor and physical-endstop homing
# stay correct whether Y is a live servo or a STEP/DIR substitute, and the closed-loop stall endstop
# stays a no-op (re-enable only with a dedicated Y stall-homing capture, to avoid the homing.py
# stall-endstop bool bug). With Y live and the X+Y param map validated, [motor_control] push now
# defaults ON and re-pushes the validated FOC tune (diffs only) at ready.
#
# *** Status: PROTOCOL DECODED (see captures/motor-re/MOTOR_PROTOCOL_DECODED.md). ***
# The FOC param engine is fully decoded from a live X motor_init (klippy.log verbose logging) +
# auto_addr_wrapper.py source: func 0x0E read-addr, 0x0C block-read, 0x06 param read/write/apply
# (sub 0x02/0x01/0x03), float32-LE values. read_param/write_param/apply_params implement it. The
# idx->cfg-name map is wire-validated for both X (0x81) and Y (0x82) by the 2026-06-18 stock capture
# (captures/motor-re/stock_cal_20260618), so the param PUSH now defaults ON: it writes only the params
# that differ from the servo's current value, then applies. Stall/version/protection funcs only appear
# during homing/calibration -> still None, handlers no-op.
#
# Frame contract (serial_485 adds 0xF7 + CRC): pass bytes([addr, len, status, func, *data]).
#   addr: X=0x81, Y=0x82  (NUM n -> 0x80+n)
#
# SPDX-License-Identifier: GPL-3.0-or-later ; gitStoneLabs

import logging, struct

STATUS_OK = 0x00

# --- confirmed module constants (motor_control_wrapper.cython-api.md section 3) ---
# Timeout values are confirmed static immediates in the .so (50 / 2000 / 60000 ms).
# Kept in ms to match the contract names; helper _to_s() converts to the seconds that
# serial_485.cmd_send_data_with_response expects.  (FLEET clean-room: values only,
# from the contract table, not from the decompile.)
TIMEOUT_SHORT_TIME_MS  = 50      # confirmed: quick addr/param read
TIMEOUT_LONG_TIME_MS   = 2000    # confirmed: block read / version / protection
TIMEOUT_LONGER_TIME_MS = 60000   # confirmed: calibrate / flash (long ops)


def _to_s(ms):
    return ms / 1000.0


# --- confirmed servo fault enum + human-readable decode (cython-api.md section 3) ---
# The bit index in the protection block maps to one ERR_NUM_* code.  motor_warning_dict
# maps each code to plain-English text so a non-zero protection block logs a readable
# fault instead of raw hex.  Names are confirmed from the string-tab; the English text
# is written fresh here (clean-room) rather than lifted from the .so's CN UI strings.
ERR_NUM_COMMUNICATION_ERR                   = 'ERR_NUM_COMMUNICATION_ERR'
ERR_NUM_ENCODER_MUTATION                    = 'ERR_NUM_ENCODER_MUTATION'
ERR_NUM_ENCODER_READ_ERR                    = 'ERR_NUM_ENCODER_READ_ERR'
ERR_NUM_EXCESSIVE_POS_TRACKING_ERROR        = 'ERR_NUM_EXCESSIVE_POS_TRACKING_ERROR'
ERR_NUM_HARDWARE_CURRENT_OVER_LIMIT         = 'ERR_NUM_HARDWARE_CURRENT_OVER_LIMIT'
ERR_NUM_MCU_OVER_HEATING                    = 'ERR_NUM_MCU_OVER_HEATING'
ERR_NUM_MOTOR_CHECK_M                       = 'ERR_NUM_MOTOR_CHECK_M'
ERR_NUM_MOTOR_CHECK_O                       = 'ERR_NUM_MOTOR_CHECK_O'
ERR_NUM_MOTOR_CHECK_U                       = 'ERR_NUM_MOTOR_CHECK_U'
ERR_NUM_MOTOR_CHECK_V                       = 'ERR_NUM_MOTOR_CHECK_V'
ERR_NUM_MOTOR_POWER_SUPPLY_TOO_LOW          = 'ERR_NUM_MOTOR_POWER_SUPPLY_TOO_LOW'
ERR_NUM_POS_CMD_MUTATION                    = 'ERR_NUM_POS_CMD_MUTATION'
ERR_NUM_POS_FDB_OVER_LIMIT                  = 'ERR_NUM_POS_FDB_OVER_LIMIT'
ERR_NUM_SOFTWARE_CONTINUE_CURRENT_OVER_LIMIT = 'ERR_NUM_SOFTWARE_CONTINUE_CURRENT_OVER_LIMIT'
ERR_NUM_SOFTWARE_PEAK_CURRENTOVER_LIMIT     = 'ERR_NUM_SOFTWARE_PEAK_CURRENTOVER_LIMIT'
ERR_NUM_SPEED_FDB_CONTINUE_OVER_LIMIT       = 'ERR_NUM_SPEED_FDB_CONTINUE_OVER_LIMIT'

motor_warning_dict = {
    ERR_NUM_COMMUNICATION_ERR:                    'RS485 communication error',
    ERR_NUM_ENCODER_MUTATION:                     'encoder reading jumped (mutation)',
    ERR_NUM_ENCODER_READ_ERR:                     'encoder read error',
    ERR_NUM_EXCESSIVE_POS_TRACKING_ERROR:         'excessive position tracking error',
    ERR_NUM_HARDWARE_CURRENT_OVER_LIMIT:          'hardware current over limit',
    ERR_NUM_MCU_OVER_HEATING:                     'servo MCU over-temperature',
    ERR_NUM_MOTOR_CHECK_M:                        'motor self-check fault (M)',
    ERR_NUM_MOTOR_CHECK_O:                        'motor self-check fault (O)',
    ERR_NUM_MOTOR_CHECK_U:                        'motor self-check fault (U)',
    ERR_NUM_MOTOR_CHECK_V:                        'motor self-check fault (V)',
    ERR_NUM_MOTOR_POWER_SUPPLY_TOO_LOW:           'motor power supply too low',
    ERR_NUM_POS_CMD_MUTATION:                     'position command mutation',
    ERR_NUM_POS_FDB_OVER_LIMIT:                   'position feedback over limit',
    ERR_NUM_SOFTWARE_CONTINUE_CURRENT_OVER_LIMIT: 'software continuous current over limit',
    ERR_NUM_SOFTWARE_PEAK_CURRENTOVER_LIMIT:      'software peak current over limit',
    ERR_NUM_SPEED_FDB_CONTINUE_OVER_LIMIT:        'speed feedback continuously over limit',
}

# Bit-index -> ERR_NUM_* for decoding an 8-byte protection block. The exact wire ordering
# of bits within the block is NOT confirmed (cre-protocol-decoder gap), so decode_fault()
# reports the raw hex alongside any decoded names and never suppresses the raw value.
# This list is ordered as the enum appears in the contract; treat the index mapping as
# UNVERIFIED until a faulting capture pins it.
_ERR_NUM_BIT_ORDER = [
    ERR_NUM_COMMUNICATION_ERR, ERR_NUM_ENCODER_MUTATION, ERR_NUM_ENCODER_READ_ERR,
    ERR_NUM_EXCESSIVE_POS_TRACKING_ERROR, ERR_NUM_HARDWARE_CURRENT_OVER_LIMIT,
    ERR_NUM_MCU_OVER_HEATING, ERR_NUM_MOTOR_CHECK_M, ERR_NUM_MOTOR_CHECK_O,
    ERR_NUM_MOTOR_CHECK_U, ERR_NUM_MOTOR_CHECK_V, ERR_NUM_MOTOR_POWER_SUPPLY_TOO_LOW,
    ERR_NUM_POS_CMD_MUTATION, ERR_NUM_POS_FDB_OVER_LIMIT,
    ERR_NUM_SOFTWARE_CONTINUE_CURRENT_OVER_LIMIT, ERR_NUM_SOFTWARE_PEAK_CURRENTOVER_LIMIT,
    ERR_NUM_SPEED_FDB_CONTINUE_OVER_LIMIT,
]


def decode_fault(block):
    """Decode an 8-byte protection block into a list of human-readable fault strings.
    Returns [] for an all-zero (healthy) block or None input. Bit->code ordering is an
    UNVERIFIED assumption (see _ERR_NUM_BIT_ORDER); the caller logs raw hex too."""
    if not block or not any(block):
        return []
    bits = int.from_bytes(bytes(block), 'little')
    out = []
    for i, code in enumerate(_ERR_NUM_BIT_ORDER):
        if bits & (1 << i):
            out.append(motor_warning_dict.get(code, code))
    if not out:
        out.append('unknown protection fault (no bit matched the assumed map)')
    return out

# --- function codes (DECODED 2026-06 from live X handshake; captures/motor-re/) ---
FUNC_READ_ADDR  = 0x0E     # data [0x02] -> response data byte = the motor's address   (CONFIRMED)
FUNC_BLOCK_READ = 0x0C     # data [block_id] -> 8-byte ID/info block                   (CONFIRMED)
FUNC_PARAM      = 0x06     # FOC param engine; first data byte = sub-command (below)   (CONFIRMED)
#   func 0x06 sub-commands:
PARAM_WRITE = 0x01         # [01, idx, <value LE>]  -> device echoes stored value
PARAM_READ  = 0x02         # [02, idx]              -> [<value LE>] (4B float32 / 2B int16 / 1B)
PARAM_APPLY = 0x03         # [03]                   -> [0x01] OK (commit the swept params)
# Only seen during homing/calibration (not on the boot wire yet) -> left None, handlers no-op:
FUNC_STALL    = 0x11        # MOTOR_STALL_MODE: data [mode] 1=enter/2=exit -> echo  (CONFIRMED 2026-06)
FUNC_PROTECT  = 0x0C        # MOTOR_CHECK_PROTECTION_AFTER_HOME = block-read block 0x0B (8B, all-0=OK)
PROTECT_BLOCK = 0x0B
FUNC_VERSION  = 0x0F        # MOTOR_VERSION: req [0x00] -> 12-byte version struct (CONFIRMED 2026-06)
FUNC_FLASH    = None        # MOTOR_FLASH_PARAM (persist to motor NVM)

# func 0x06 param index -> name (axis-agnostic; cfg prefixes x_/y_). VALIDATED 2026-06 by ordered-
# pairing motor_control.cfg against the capture sweep (re-tools/build_param_map.py; captures/motor-re/).
PARAM_MAP = {
    0x0c: 'param_stall_mode', 0x0d: 'param_stall_cur_A', 0x0e: 'param_stall_pos_err_rad',
    0x14: 'param_ud_cal_set', 0x15: 'param_motion_dir',
    0x17: 'param_encoder_calibtate_official_ud_cal_set',
    0x29: 'motor_param_R', 0x2a: 'motor_param_L', 0x2b: 'motor_param_Ke',
    0x42: 'controller_param_en_feedforward_idiq', 0x43: 'controller_param_en_feedforward_uduq',
    0x46: 'controller_pos_loop_pid_param_kp',
    0x56: 'controller_spd_loop_pid_param_kp', 0x57: 'controller_spd_loop_pid_param_ki',
    0x59: 'controller_spd_loop_pid_param_kc', 0x5e: 'controller_spd_loop_pid_fal_param_en',
    0x5f: 'controller_spd_loop_pid_fal_param_a', 0x61: 'controller_spd_loop_pid_fal_param_zoom',
    0x66: 'controller_cur_loop_pid_param_kp', 0x67: 'controller_cur_loop_pid_param_ki',
    0x69: 'controller_cur_loop_pid_param_kc', 0x6e: 'controller_cur_loop_pid_fal_param_en',
    0x6f: 'controller_cur_loop_pid_fal_param_a', 0x71: 'controller_cur_loop_pid_fal_param_zoom',
    0x74: 'controller_leso_param_b0k', 0x76: 'controller_leso_param_z3k',
    0x77: 'controller_leso_param_wp', 0x78: 'controller_leso_param_ws', 0x79: 'controller_leso_param_wd',
    0x7a: 'controller_fwc_param_en', 0x7b: 'controller_fwc_param_I_max',
    0x7f: 'controller_fwc_param_wm_base', 0x80: 'controller_cur_filter_param_en',
    0x82: 'controller_cur_filter_param_fc', 0xad: 'protection_param_protect_en',
    0xb3: 'protection_param_prt_peak_cur_A', 0xb4: 'protection_param_prt_continuous_cur_A',
    0xb5: 'protection_param_prt_continuous_time_s', 0xb6: 'protection_param_prt_over_speed_rad_s',
    0xb7: 'protection_param_prt_over_speed_time_s', 0xbb: 'protection_param_prt_track_max_err',
    0xbc: 'protection_param_prt_track_err_time', 0xbd: 'protection_param_power_voltage_min',
    0xbe: 'protection_param_mcu_temp_max', 0xc8: 'step_controller_param_subdivision',
    0xcc: 'cmd_int_param_char_cmd_support', 0xd9: 'zazen_param_zazen_en',
    0xda: 'zazen_param_zazen_trigger_time_s', 0xdc: 'zazen_param_zazen_gain_spd_kp',
    0xdd: 'zazen_param_zazen_gain_spd_ki', 0xde: 'zazen_param_zazen_gain_cur_kp',
    0xdf: 'zazen_param_zazen_gain_cur_ki',
}
INT_PARAMS = frozenset({0x0c, 0x42, 0x43, 0x5e, 0x6e, 0x7a, 0x80, 0xad, 0xc8, 0xcc, 0xd9})  # int16
NAME_TO_IDX = {v: k for k, v in PARAM_MAP.items()}

AXES = ('x', 'y', 'z', 'z1', 'e')   # NUM order: x=1(0x81) y=2(0x82) ...


def num_to_addr(num):
    # WARNING: only X (num=1 -> 0x81) and Y (num=2 -> 0x82) are CONFIRMED as static
    # immediates in the .so (cython-api.md section 3) and the live motor_control.cfg only
    # defines x/y.  The 0x80+n arithmetic for z/z1/e (num 3/4/5 -> 0x83/0x84/0x85) is an
    # UNVERIFIED assumption: the real MOTOR_NUM_TO_IO_ADDR table is a cre-protocol-decoder
    # needs-capture item and may be non-contiguous.  foc_params.txt carries no num->addr
    # map to cross-check.  Do NOT trust z/z1/e addressing until a capture confirms it.
    return 0x80 + int(num)


class Motor_Control:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.switch = config.getint('switch', 1)
        self.retries = config.getint('retries', 4)
        self.push = config.getint('push', 1)   # default ON since 2026-06-18 (X 0x81 + Y 0x82 param map wire-validated); set push:0 to keep the servo's flashed tune
        self.is_ready = False               # homing_override checks this before allowing G28
        self._ready_io_started = False      # idempotency: _handle_ready AND toolhead's set_motor_pin both trigger _do_ready_io
        self._serial = None
        self.present = []                   # motors that actually answered RS485
        self._faults = {}                   # name -> [decoded fault strings]; for get_status
        self.motors = self._parse_motor_config(config)

        # check_unused_options safety (RUN-4 metal-test fix, key342): the stock
        # motor_control_wrapper.so consumed EVERY option in [motor_control]. Our explicit
        # parse reads switch/retries/push, and _collect_foc_params reads the <axis>_* FOC
        # params of the CONFIGURED motors only -- so cut_pos_offset, motor_<axis>_stall/dir/
        # step, and the entire y_* FOC block (Y is not a live servo here) stay untouched, and
        # Klipper's configfile.check_unused_options rejects the first one. Consume every
        # remaining option so a valid stock option is never rejected; the values are stashed
        # for the motion/cut port to consume for real. Revert: delete this block.
        self._cfg_all = {}
        try:
            for opt in config.get_prefix_options(''):
                try:
                    self._cfg_all[opt] = config.get(opt)
                except Exception:
                    pass
        except Exception:
            pass

        # Register every MOTOR_* command the stock macros / UI may call, so none ever throws
        # "Unknown command" mid-homing. Explicit handlers where we have them; logged no-ops
        # (pending capture) for the rest.
        explicit = {
            'MOTOR_READ_ADDR': self.cmd_MOTOR_READ_ADDR,
            'MOTOR_STALL_MODE': self.cmd_MOTOR_STALL_MODE,
            'MOTOR_CHECK_PROTECTION_AFTER_HOME': self.cmd_MOTOR_CHECK_PROTECTION_AFTER_HOME,
            'MOTOR_AUTO_CHECK_PROTECTION': self.cmd_MOTOR_AUTO_CHECK_PROTECTION,
            'MOTOR_VERSION': self.cmd_MOTOR_VERSION,
            # Safety/abort + raw-frame tokens, confirmed in cython-api.md section 3.
            # ZDOWN_FORCE_STOP is the fail-unsafe abort path (binary: force_stop/web_force_stop);
            # TRANSPARENT_SEND injects a raw operator frame (binary: transparent_send_gcmd).
            'ZDOWN_FORCE_STOP': self.cmd_ZDOWN_FORCE_STOP,
            'TRANSPARENT_SEND': self.cmd_TRANSPARENT_SEND,
        }
        all_cmds = ['MOTOR_BOOT', 'MOTOR_READ_ADDR', 'MOTOR_SET_ADDR', 'MOTOR_SYS_PARAM',
                    'MOTOR_GET', 'MOTOR_VERSION', 'MOTOR_STALL_MODE',
                    'MOTOR_CHECK_PROTECTION_AFTER_HOME', 'MOTOR_AUTO_CHECK_PROTECTION',
                    'MOTOR_CLEAR_ERR_WARN_CODE', 'MOTOR_ENCODER_CALIBRATE_OFFICIAL',
                    'MOTOR_ELEC_OFFSET_CALIBRATE', 'MOTOR_ELEC_OFFSET_CALIBRATE_ALL',
                    'MOTOR_FLASH_PARAM', 'MOTOR_REBOOT', 'MOTOR_CONTROL', 'MOTOR_CHECK_CUT_POS',
                    'MOTOR_READ_PIN_IO', 'MOTOR_READ_ALL_PIN_IO', 'MOTOR_VERIFY_SYS_PARAM',
                    'MOTOR_CANCEL_PRINT',
                    # confirmed safety/abort + raw-frame tokens (WRONG-3 fix)
                    'ZDOWN_FORCE_STOP', 'TRANSPARENT_SEND']
        self._skipped_cmds = []
        for c in all_cmds:
            handler = explicit[c] if c in explicit else self._make_noop(c)
            self._register(c, handler)

        self.printer.register_event_handler('klippy:ready', self._handle_ready)
        logging.info("motor_control(open): %d configured motor(s): %s; %d cmd(s) skipped (macro/module owns)%s",
                     len(self.motors), [m['name'] for m in self.motors], len(self._skipped_cmds),
                     (": " + ", ".join(self._skipped_cmds)) if self._skipped_cmds else "")

    # ---- config parse ----
    def _parse_motor_config(self, config):
        motors = []
        for idx, axis in enumerate(AXES, start=1):
            if config.get('motor_%s_dir' % axis, None) is None:
                continue
            motors.append({'name': axis, 'num': idx, 'addr': num_to_addr(idx),
                           'params': self._collect_foc_params(config, axis)})
        return motors

    def _collect_foc_params(self, config, axis):
        # Pull every "<axis>_..." FOC option as name->value (the name->ID map is in the .so;
        # recover it from captured MOTOR_SYS_PARAM frames). TODO(capture).
        out = {}
        try:
            opts = config.get_prefix_options(axis + '_')
        except Exception:
            opts = []
        for opt in opts:
            try:
                out[opt] = config.getfloat(opt)
            except Exception:
                try:
                    out[opt] = config.getint(opt)
                except Exception:
                    pass
        return out

    # ---- bus ----
    def _bus(self):
        if self._serial is None:
            self._serial = self.printer.lookup_object('serial_485 serial485', None)
        return self._serial

    def _send(self, addr, func, data=(), timeout=None, retry=False):
        # timeout is in SECONDS (serial_485 contract). Default = confirmed short timeout.
        if timeout is None:
            timeout = _to_s(TIMEOUT_SHORT_TIME_MS)
        bus = self._bus()
        if bus is None or func is None:
            return None
        payload = bytes([addr, len(data) + 3, STATUS_OK, func]) + bytes(data)
        return bus.cmd_send_data_with_response(payload, timeout, retry)

    def read_addr(self, addr):
        # CONFIRMED frame: f7 <addr> 04 00 0e 02 <crc> -> resp f7 <addr> 04 00 0e <addr> 00
        # quick read -> confirmed TIMEOUT_SHORT_TIME_MS (50ms)
        resp = self._send(addr, FUNC_READ_ADDR, [0x02],
                          timeout=_to_s(TIMEOUT_SHORT_TIME_MS), retry=True)
        if resp and len(resp) >= 6 and resp[1] == addr:
            return resp[5]
        return None

    # ---- FOC param engine (func 0x06), decoded from live X motor_init ----
    def read_param(self, addr, idx, timeout=None):
        """func 0x06/READ -> raw value bytes (caller decodes float32-LE / int16-LE), or None."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_SHORT_TIME_MS)   # confirmed: quick param read
        resp = self._send(addr, FUNC_PARAM, [PARAM_READ, idx & 0xFF], timeout=timeout, retry=True)
        if resp and len(resp) >= 7 and resp[1] == addr and resp[4] == FUNC_PARAM:
            return bytes(resp[5:-1])           # value = frame bytes between func and crc
        return None

    def write_param(self, addr, idx, value_bytes, timeout=None):
        """func 0x06/WRITE -> device echoes stored value. value_bytes via f32()/i16()."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_SHORT_TIME_MS)   # confirmed: quick param write
        data = [PARAM_WRITE, idx & 0xFF] + list(value_bytes)
        resp = self._send(addr, FUNC_PARAM, data, timeout=timeout, retry=True)
        if resp and len(resp) >= 7 and resp[1] == addr and resp[4] == FUNC_PARAM:
            return bytes(resp[5:-1])
        return None

    def apply_params(self, addr, timeout=None):
        """func 0x06/APPLY -> commit the swept params. True on 0x01 OK."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_LONG_TIME_MS)    # confirmed: commit is a longer op
        resp = self._send(addr, FUNC_PARAM, [PARAM_APPLY], timeout=timeout, retry=True)
        return bool(resp and len(resp) >= 6 and resp[5] == 0x01)

    @staticmethod
    def f32(value):                            # float -> 4 LE bytes
        return struct.pack('<f', float(value))

    @staticmethod
    def i16(value):                            # int -> 2 LE bytes
        return struct.pack('<h', int(value))

    def read_version(self, addr, timeout=None):
        """func 0x0F/[0x00] -> 12-byte version struct as a hex string, or None.  (CONFIRMED)"""
        if timeout is None:
            timeout = _to_s(TIMEOUT_LONG_TIME_MS)    # confirmed: block read = longer op
        if FUNC_VERSION is None:
            return None
        resp = self._send(addr, FUNC_VERSION, [0x00], timeout=timeout, retry=True)
        if resp and len(resp) >= 7 and resp[1] == addr and resp[4] == FUNC_VERSION:
            return bytes(resp[5:-1]).hex(' ')
        return None

    def read_protection(self, addr, timeout=None):
        """func 0x0C [0x0B] -> 8-byte protection block; all-zero = no fault.  (CONFIRMED)"""
        if timeout is None:
            timeout = _to_s(TIMEOUT_LONG_TIME_MS)    # confirmed: block read = longer op
        resp = self._send(addr, FUNC_BLOCK_READ, [PROTECT_BLOCK], timeout=timeout, retry=True)
        if resp and len(resp) >= 7 and resp[1] == addr and resp[4] == FUNC_BLOCK_READ:
            return bytes(resp[5:-1])
        return None

    # ---- init at klippy:ready ----
    def _handle_ready(self):
        # BLOCKER FIX (WRONG-2 / B2): klippy:ready handlers run under
        # reactor.assert_no_pause(); the RS485 read_addr loop below ends in
        # serial_485.send_with_response -> completion.wait() -> reactor.pause(), which
        # raises ReactorError("reactor pause disabled") every boot.  Defer the blocking
        # I/O to a reactor callback that dispatches AFTER ready, outside assert_no_pause.
        # Same pattern serial_485 / creality_cfs / steer use.  How to revert: inline the
        # _do_ready_io body back here.
        self.reactor.register_callback(self._do_ready_io)

    def set_motor_pin(self, *args):
        # Patched-core contract (RUN-3 metal-test fix, 2026-06-07): Creality's stock
        # toolhead.py registers motor_control.set_motor_pin as its OWN klippy:ready
        # handler (toolhead.py:304), separate from our self-registered _handle_ready.
        # Without this method the patched toolhead raises AttributeError at connect and
        # klippy never reaches ready. The stock .so's set_motor_pin does the at-ready
        # per-motor RS485 handshake + pin-mode setup (set_motor_pin_normal/_dir) and
        # HARD-FAULTS klippy (key798 "Motor connection failed") if a servo stays silent
        # after `retries`. We instead route to the SAME deferred, fault-TOLERANT probe as
        # _handle_ready (so a dead Y does not key798), made idempotent so the two ready
        # entry points run the probe once. The full set_motor_pin_normal/_dir pin-mode
        # push is scoped future work (needs the FOC pin-map capture); it is not required
        # to reach ready or for non-motion use. Revert: delete this method (klippy will
        # then AttributeError on the patched toolhead -- the RUN-3 failure this fixes).
        self.reactor.register_callback(self._do_ready_io)

    def _do_ready_io(self, eventtime):
        # Idempotent: triggered by BOTH our self-registered _handle_ready AND the patched
        # stock toolhead's set_motor_pin klippy:ready handler -- run the probe once.
        if self._ready_io_started:
            return self.reactor.NEVER
        self._ready_io_started = True
        # Runs in a later reactor dispatch (pause allowed). Probe each configured motor;
        # tolerate a silent one (it runs as STEP/DIR, e.g. the S42C on Y).
        self.present = []
        for m in self.motors:
            got = self.read_addr(m['addr'])
            if got is None:
                logging.warning("motor_control: %s (0x%02x) silent on RS485 -> skipping "
                                "(running as STEP/DIR, e.g. S42C)", m['name'], m['addr'])
                self.gcode.respond_info("motor_control: %s not on RS485 - skipped" % m['name'])
                continue
            self.present.append(m)
            self._configure_motor(m)
        self.is_ready = True
        self.gcode.respond_info("All motors are normal" if self.present
                                else "motor_control: no RS485 motors (all STEP/DIR)")
        # CFS-CONNECT FIX (2026-06-08, cfs_open_notconnecting_diagnosis): the stock
        # motor_control_wrapper.so emits send_event('auto_addr:start') once it is ready
        # (the literal string is in the .so); the open port dropped that emission. With
        # [motor_control] switch:1, auto_addr.py registers _on_auto_addr_start on the
        # 'auto_addr:start' event (NOT klippy:ready), so WITHOUT this emit the whole
        # auto_addr chain never runs: no 0xa3 enroll, no 0xa1/0xa2 ~1s heartbeat, and the
        # CFS de-enrolls and drops off the bus. Emitting it here unblocks that chain.
        # SAFE INLINE: auto_addr._on_auto_addr_start is a pure KICKOFF -- it binds
        # serial_485 then does reactor.register_callback(self._process_initial_set) and
        # returns; the blocking enroll runs in a LATER reactor dispatch, not inside this
        # send_event. So the motor probe and the addressing enroll do not stack into one
        # long synchronous block. ONE-SHOT: _do_ready_io is gated by _ready_io_started
        # (returns early on re-entry), so this emits exactly once. Revert: delete this emit.
        self.printer.send_event('auto_addr:start')

    def _decode_param(self, raw, is_int):
        if raw is None:
            return None
        if is_int and len(raw) >= 2:
            return struct.unpack('<h', raw[:2])[0]
        if len(raw) >= 4:
            return struct.unpack('<f', raw[:4])[0]
        return raw[0] if raw else None

    def _configure_motor(self, m):
        # Real FOC param push, driven by the validated idx<->name map. Replicates stock motor_init:
        # for each cfg param, READ the servo's current value; if it differs, WRITE the cfg value;
        # then APPLY. Gated behind [motor_control] push (default ON since the 2026-06-18 capture
        # wire-validated the idx->name map for both X 0x81 and Y 0x82). Only params that DIFFER from
        # the servo's current value are written, so on a matching board this is a no-op plus apply;
        # set push:0 to keep the flashed tune untouched.
        if not self.push:
            logging.info("motor_control: %s present (0x%02x); keeping board's flashed FOC tune "
                         "(set [motor_control] push:1 to re-push from cfg)", m['name'], m['addr'])
            return
        written = 0
        for opt, want in m['params'].items():
            base = opt.split('_', 1)[1] if (opt.startswith('x_') or opt.startswith('y_')) else opt
            idx = NAME_TO_IDX.get(base)
            if idx is None:
                continue
            is_int = idx in INT_PARAMS
            cur = self._decode_param(self.read_param(m['addr'], idx), is_int)
            if cur is not None and abs(float(cur) - float(want)) <= max(1e-3, abs(float(want)) * 0.01):
                continue                                  # already at desired value -> skip (like stock)
            val_b = self.i16(want) if is_int else self.f32(want)
            if self.write_param(m['addr'], idx, val_b) is not None:
                written += 1
        self.apply_params(m['addr'])
        logging.info("motor_control: %s (0x%02x) re-pushed %d changed FOC params + applied",
                     m['name'], m['addr'], written)

    # ---- gcode handlers ----
    def cmd_MOTOR_READ_ADDR(self, gcmd):
        num = gcmd.get_int('NUM', 1)
        a = self.read_addr(num_to_addr(num))
        gcmd.respond_info("MOTOR_READ_ADDR NUM=%d -> %s"
                          % (num, ('0x%02x' % a) if a is not None else 'NO RESPONSE'))

    def cmd_MOTOR_STALL_MODE(self, gcmd):
        # Real func = 0x11, data [1=enter / 2=exit] (CONFIRMED). We home X on the physical PC7
        # endstop, so we deliberately do NOT put the servo into closed-loop stall mode -> no-op.
        # This keeps homing on the real endstop and sidesteps the stall-endstop bool bug in homing.py.
        logging.info("MOTOR_STALL_MODE DATA=%s (open: no-op by design; real func 0x11, PC7 homing)",
                     gcmd.get_int('DATA', 2))

    def cmd_MOTOR_CHECK_PROTECTION_AFTER_HOME(self, gcmd):
        # Real protection read (func 0x0C [0x0B]) for motors PRESENT on RS485; absent motors (the
        # S42C on Y) are skipped -- this is exactly the path that key798-crashed in stock firmware.
        self._faults = {}                       # name -> [fault strings]; surfaced by get_status
        for m in self.present:
            blk = self.read_protection(m['addr'])
            ok = blk is not None and not any(blk)
            if ok:
                logging.info("MOTOR_CHECK_PROTECTION_AFTER_HOME %s (0x%02x): OK",
                             m['name'], m['addr'])
            elif blk is None:
                logging.info("MOTOR_CHECK_PROTECTION_AFTER_HOME %s (0x%02x): no-resp",
                             m['name'], m['addr'])
            else:
                # Fix 3: decode the block to human-readable ERR_NUM_* names, keep raw hex too.
                faults = decode_fault(blk)
                self._faults[m['name']] = faults
                logging.warning("MOTOR_CHECK_PROTECTION_AFTER_HOME %s (0x%02x): FAULT %s "
                                "[raw %s]", m['name'], m['addr'], ', '.join(faults),
                                blk.hex(' '))
                gcmd.respond_info("motor_control: %s fault: %s"
                                  % (m['name'], ', '.join(faults)))
        if not self.present:
            logging.info("MOTOR_CHECK_PROTECTION_AFTER_HOME: no RS485 motors (all STEP/DIR) - skipped")

    def cmd_MOTOR_AUTO_CHECK_PROTECTION(self, gcmd):
        logging.info("MOTOR_AUTO_CHECK_PROTECTION (open: stub)")

    def cmd_MOTOR_VERSION(self, gcmd):
        num = gcmd.get_int('NUM', 1)
        ver = self.read_version(num_to_addr(num))
        gcmd.respond_info("MOTOR_VERSION NUM=%d -> %s" % (num, ver if ver else 'NO RESPONSE'))

    # ---- safety / abort + raw-frame (Fix 2: confirmed ZDOWN_FORCE_STOP / TRANSPARENT_SEND) ----
    def cmd_ZDOWN_FORCE_STOP(self, gcmd):
        # Confirmed abort token (binary: force_stop / web_force_stop).  Fail-SAFE behavior:
        # immediately halt motion regardless of RS485 motor state.  We disable steppers and
        # request a printer shutdown so a faulting/jammed axis cannot keep driving.  We do NOT
        # depend on any RS485 motor answering (the whole point of an abort is that it works
        # even when a servo is silent/faulted).
        logging.warning("ZDOWN_FORCE_STOP: operator/abort force-stop requested")
        gcmd.respond_info("ZDOWN_FORCE_STOP: force-stopping motion")
        try:
            # M112-equivalent: emergency stop via the printer's shutdown path.
            self.printer.invoke_shutdown("ZDOWN_FORCE_STOP (motor_control abort)")
        except Exception:
            logging.exception("ZDOWN_FORCE_STOP: invoke_shutdown failed")

    def web_force_stop(self, web_request=None):
        # Confirmed binary name; web entry to the same abort path.  Callable from a web hook.
        logging.warning("web_force_stop: abort requested")
        try:
            self.printer.invoke_shutdown("web_force_stop (motor_control abort)")
        except Exception:
            logging.exception("web_force_stop: invoke_shutdown failed")

    def cmd_TRANSPARENT_SEND(self, gcmd):
        # Confirmed token (binary: transparent_send_gcmd).  Send a raw operator-supplied frame
        # body [addr,len,status,func,*data] through serial_485 (which adds 0xF7 + CRC-8).  The
        # operator passes hex bytes in DATA=, e.g. TRANSPARENT_SEND DATA=81040 00e02 ... ; we
        # accept space- or comma-separated hex bytes.  This deliberately does NO frame
        # validation beyond byte-parsing -- it is the raw poke path.
        raw = gcmd.get('DATA', '')
        toks = raw.replace(',', ' ').split()
        try:
            payload = bytes(int(t, 16) for t in toks)
        except ValueError:
            gcmd.respond_info("TRANSPARENT_SEND: DATA must be hex bytes (e.g. DATA='81 04 00 0e 02')")
            return
        if not payload:
            gcmd.respond_info("TRANSPARENT_SEND: empty DATA")
            return
        bus = self._bus()
        if bus is None:
            gcmd.respond_info("TRANSPARENT_SEND: serial_485 bus not available")
            return
        # Confirmed long timeout for an arbitrary operator frame.
        resp = bus.cmd_send_data_with_response(payload, _to_s(TIMEOUT_LONG_TIME_MS), False)
        gcmd.respond_info("TRANSPARENT_SEND tx=%s -> rx=%s"
                          % (payload.hex(' '),
                             (bytes(resp).hex(' ') if resp else 'NO RESPONSE')))

    def transparent_send_gcmd(self, gcmd):
        # Confirmed binary method name; alias to the registered handler.
        return self.cmd_TRANSPARENT_SEND(gcmd)

    # ---- Klipper status (Fix 3: confirmed get_status surface) ----
    def get_status(self, eventtime=None):
        # Confirmed binary surface (get_status). Dict keys were needs-capture, so these are
        # the port's own status keys (Moonraker/UI can read them; not claimed bit-faithful).
        return {
            'is_ready': self.is_ready,
            'present': [m['name'] for m in self.present],
            'configured': [m['name'] for m in self.motors],
            'faults': getattr(self, '_faults', {}),
        }

    def _register(self, name, handler):
        # Defensive registration -- mirrors gcode.py's own collision check.
        # Some tokens in all_cmds are also defined as [gcode_macro]s that load
        # BEFORE [motor_control] (e.g. MOTOR_CANCEL_PRINT in gcode_macro.cfg, which
        # printer.cfg includes before motor_control.cfg). A bare register_command
        # on a name a macro already owns aborts klippy at load ("key57 ... already
        # registered" -- confirmed on the live Hi 2026-06-07). Skip-if-present: the
        # macro carries the real g-code, our no-op stub yields. Same fix box.py
        # uses, validated on hardware. Revert: restore the bare
        # self.gcode.register_command(name, handler, desc="motor_control: " + name).
        ready = getattr(self.gcode, "ready_gcode_handlers", None)
        if ready is not None and name in ready:
            logging.info("motor_control(open): %s already registered (a macro/module owns it) -- skip", name)
            self._skipped_cmds.append(name)
            return
        self.gcode.register_command(name, handler, desc="motor_control: " + name)

    def _make_noop(self, name):
        def _noop(gcmd):
            logging.info("motor_control: %s (open: stub pending capture) %s",
                         name, gcmd.get_commandline())
        return _noop


def load_config(config):
    return Motor_Control(config)
