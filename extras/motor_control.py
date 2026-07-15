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
# CHANGELOG (2026-07-03 NIGHT, bus-collision verdict build; LA captures 11/13 + stock coldboot):
#   VERDICT  The boot-sweep "~97% loss" is NOT TX-pacing and NOT host RX: the LA shows the
#            servo ANSWERING 427 of 444 sweep requests (frames ~80 ms apart, nothing rapid),
#            with each reply DESTROYED ON THE WIRE by a byte-identical second transmission
#            offset 4-60 us (bit-exact AND-superposition match; Y 0x82 requests draw zero
#            bursts, box 0x01 exchanges never garble). Two devices answer 0x81. No Python
#            (or C-shim) pacing change can fix physical contention -- those fix paths are
#            CLOSED by this evidence, not deferred.
#   STALL-GATE  cmd_MOTOR_STALL_MODE now sends the G28 arm (DATA=1, and 3) ONLY for motors
#            whose FOC sweep fully verified (m['configured']); the disarm (DATA=2) always
#            sends. An unconfigured servo armed 11 01 streams 11 01 at ~2 kHz for the whole
#            G28 move (24,976 frames, cal-09) where stock stays silent -- gate until the
#            sweep runs clean. MOTOR_CHECK_CUT_POS likewise REFUSES an unverified X (the
#            0x03 trip depends on stall params the sweep could not write; pushing anyway
#            grinds 90 s and cannot trip). Fail-safe refusal, NOT a targeted-write band-aid.
#   BOOT-PARITY  Restored stock's per-motor post-enumerate frames the open port omitted
#            (finish-line H6), byte-spec'd from the stock coldboot LA (t=60.63-60.79):
#            0c 0b protection read (answered, all-zero) then BLIND 0c 05 (no reply on the
#            stock wire), X then Y, ~20 ms cadence, before the pre-sweep settle. 0c05's
#            function is undecoded; it is sent because stock sends it every boot.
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

# --- broadcast wake (CONFIRMED 2026-06-26 stock_servo capture, stock_motor.log:91) ---
# Stock motor_init's VERY FIRST bus frame, before any directed servo read, is a broadcast
# read-addr: f7 ff 04 00 0e 01 <crc> -> recv_result:None (no reply expected). The directed
# reads f7 81/82 04 00 0e 02 follow ~258ms later and DO answer. On this hardware the open
# port skipped this frame and every directed read times out; the box at 0x01 (which needs no
# motor wake) works at the same phase -> the missing broadcast wake is the motor-specific
# discriminator. data byte is 0x01 here (vs 0x02 for the directed read).
BROADCAST_ADDR      = 0xFF
BROADCAST_WAKE_DATA = 0x01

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
# CASE FIX (2026-07-03): Klipper's configparser lowercases option names, so the seven mixed-case
# PARAM_MAP names (0x0d param_stall_cur_A, 0x29/0x2a/0x2b R/L/Ke, 0x7b I_max, 0xb3/0xb4 peak/
# continuous current) were UNREACHABLE through a case-sensitive lookup -- the open sweep attempted
# 45 params where stock sweeps 52 (wire-proven: the 2026-07-02 stock LA cold boot reads all 52
# per servo, including every mixed-case index). Key the map lowercase; lookups lower their input.
NAME_TO_IDX = {v.lower(): k for k, v in PARAM_MAP.items()}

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
        # BUS-OWNERSHIP GATE (B1, 2026-06-30): stock runs ALL motor I/O ALONE on the 0xF7 bus in
        # _connect before any box 0xa0 enroll / 0x0a state scan. On the open stack the box.py
        # _deferred_probe 0x01-0x04 0x0a scan can otherwise interleave with the directed servo
        # reads and starve them (Y 0x82 never catches a clean window -> "silent -> skipping").
        # bus_owned is set True the instant _do_ready_io starts and cleared when it finishes; the
        # box probe checks motor_control.bus_owned and DEFERS while it is True (bounded -- see
        # _do_ready_io + box._motor_bus_busy). Public attr so box.py can read it via lookup_object.
        self.bus_owned = False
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

        # Cutter-cal constants (MOTOR_CHECK_CUT_POS). cut_pos_offset lives in [motor_control]
        # (motor_control.cfg:10 = -0.4); position_max_cut_x is the reject ceiling (decode doc
        # section 6 = 285.0, NOT present in the stock cfg so it defaults here). Both are read
        # from THIS section so the operator can override without touching [box]. The push
        # target (check_cut_pos_x_max=280) and pre-position (pre_cut_pos_x=240) live in [box]
        # and are read at command time via box._pf (single source of truth for the cut rail).
        self.cut_pos_offset = config.getfloat('cut_pos_offset', -0.4)
        self.position_max_cut_x = config.getfloat('position_max_cut_x', 285.0)

        # ---- X stall endstop on PA8 (motor_x_stall), for cutter-cal stock-match ----
        # STOCK GROUND TRUTH (all 3 cut-cal captures + motor_control_so.strings): the cut push is
        # ONE continuous slow X move that AUTO-HALTS on the X FOC servo's hardware stall pin
        # (motor_x_stall: PA8, motor_control.cfg:11) used as a Klipper sensorless-homing endstop --
        # the .so binds motor_stall_pin_name / setup_max_duration / lookup_query_command (trsync
        # homing primitives). There is NO incremental 0.5mm step loop and NO 485 protection poll
        # during the push on the wire. To replicate stock EXACTLY we build a REAL Klipper MCU_endstop
        # on PA8 here at config time (so the MCU _build_config callback registers the endstop's
        # config_endstop / endstop_home / endstop_query commands) and drive the push with
        # PrinterHoming.manual_home -- the same primitive stock's homing-style move reduces to.
        #
        # WHY THIS IS THE FIX FOR THE home_start-bool CRASH: the prior open "closed-loop stall
        # endstop" returned a bool from home_start, so homing.py (which expects a reactor completion
        # and calls multi_complete().wait() on it) raised AttributeError -> klippy shutdown. We do
        # NOT hand-roll an endstop object; we ask ppins for the genuine mcu.MCU_endstop, whose
        # home_start(print_time,...) returns the real _trigger_completion. No bool can leak.
        #
        # Resolved at config time; steppers are bound lazily at first cut-cal (kinematics aren't
        # built yet here). Tolerant: if PA8 can't be resolved (e.g. pin renamed) the cut-cal handler
        # refuses cleanly rather than crashing the printer at load.
        self._x_stall_pin = config.get('motor_x_stall', None)
        self._cut_endstop = None
        self._cut_endstop_steppers_bound = False
        if self._x_stall_pin:
            try:
                ppins = self.printer.lookup_object('pins')
                # endstop pins support invert/pullup; PA8 may be written `!PA8` / `^PA8` in cfg.
                self._cut_endstop = ppins.setup_pin('endstop', self._x_stall_pin)
                logging.info("motor_control: registered X stall endstop on %s (cutter-cal)",
                             self._x_stall_pin)
            except Exception:
                logging.exception("motor_control: could not register X stall endstop on %s; "
                                  "MOTOR_CHECK_CUT_POS will refuse rather than ram blind",
                                  self._x_stall_pin)
                self._cut_endstop = None

        # Register every MOTOR_* command the stock macros / UI may call, so none ever throws
        # "Unknown command" mid-homing. Explicit handlers where we have them; logged no-ops
        # (pending capture) for the rest.
        explicit = {
            'MOTOR_READ_ADDR': self.cmd_MOTOR_READ_ADDR,
            'MOTOR_STALL_MODE': self.cmd_MOTOR_STALL_MODE,
            'MOTOR_CHECK_PROTECTION_AFTER_HOME': self.cmd_MOTOR_CHECK_PROTECTION_AFTER_HOME,
            'MOTOR_AUTO_CHECK_PROTECTION': self.cmd_MOTOR_AUTO_CHECK_PROTECTION,
            'MOTOR_VERSION': self.cmd_MOTOR_VERSION,
            # Cutter-position calibration: rams X into the cutter post and reads the FOC-stall
            # X to derive cut_pos_x. HARDWARE-PENDING -- supervised test required (see handler).
            'MOTOR_CHECK_CUT_POS': self.cmd_MOTOR_CHECK_CUT_POS,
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
                    # C6 (2026-06-25 re-review): the stock CALIBRATE_CUT_POS macro is
                    # {G28?}; SET_LIMITS; MOTOR_CHECK_CUT_POS; M400; RESTORE_LIMITS -- all three
                    # are .so-registered (no [gcode_macro] body). Register SET_LIMITS/RESTORE_LIMITS
                    # so the macro stops aborting with "Unknown command". Bodies are capture-gated
                    # no-ops for now (they likely tighten/restore the X kinematic limit so the cut
                    # push can reach the cutter post at 280-285 past the normal envelope).
                    'SET_LIMITS', 'RESTORE_LIMITS',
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
            # 'configured' = the FOC sweep VERIFIED every cfg param on the servo (written or
            # matched) AND the apply committed. Gates the 0x11 stall arms (STALL-GATE): an
            # unconfigured servo's stall subsystem holds unknown params, so arming it floods
            # the bus (G28) or grinds without tripping (cut-cal). Set by _configure_motor.
            motors.append({'name': axis, 'num': idx, 'addr': num_to_addr(idx),
                           'params': self._collect_foc_params(config, axis),
                           'configured': False})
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
        # 2026-06-27 v2 FIX (get_response, timeout-honoring): the stock serial_485.so Wrapper
        # method cmd_send_data_with_response calls completion.wait() with NO waketime, so it
        # BLOCKS FOREVER on a no-reply read (decoded: bare wait -> reactor.NEVER) and wedges the
        # gcode pipe. Its inner Serialhdl_485 (bus._serial) exposes
        # get_response(cmd, timeout, notif_addr, notif_cmd, retries_en) which waits
        # completion.wait(monotonic()+timeout) and returns None at the deadline. Route all servo
        # I/O through _bus_request (prefers get_response on the stock .so; falls back to the open
        # serial_485.py's own timeout-honoring cmd_send_data_with_response).
        #
        # *** 2026-06-28 SERVO-SILENCE ROOT-CAUSE FIX (retry plumbing) ***
        # Ground truth (stock-capture-klippy.log, full 22MB narration): the stock firmware
        # issues EVERY directed servo frame with a retry budget and counts it down:
        #   "retries = 4, cmd = 0x81 0x4 0x0 0xe 0x2"  (read-addr)  -- 105x
        #   "retries = 3 ..." 91x, "retries = 2 ..." 84x, "retries = 1 ..." 76x
        # i.e. the servo frequently does NOT answer the first attempt; the retry is what gets
        # the reply (652 motor frames needed >0 retries vs 302 that answered on the first try).
        # The open stack here hardcoded retries OFF (single 50ms shot), so a first-attempt miss
        # was final -> X read ~5/10, Y 0/10 on the SAME servos stock reads 10/10. Pass `retry`
        # through to the transport so reads/writes/apply get stock's multi-attempt behavior.
        return self._bus_request(bus, payload, addr, func, timeout, retry)

    def _bus_request(self, bus, payload, addr, func, timeout, retry=False):
        # (addr,func) = the (notifications_addr, notifications_cmd) response-match key. On the stock
        # serial_485.so use the inner Serialhdl_485.get_response (bus._serial): it honors the
        # timeout (completion.wait(monotonic()+timeout)) and returns None on no reply, unlike the
        # Wrapper's cmd_send_data_with_response which waits with no waketime and hangs. The open
        # serial_485.py has no _serial and its cmd_send_data_with_response DOES honor the timeout,
        # so fall back to it.
        #
        # *** 2026-06-28 retry fix ***: the 5th arg (retries_en / retry) was previously hardcoded
        # False on BOTH paths, making every servo transaction a single 50ms shot. That is the
        # direct cause of the ~40% answer rate. Thread the caller's `retry` flag here instead so
        # read_addr/read_param/write_param/apply_params (which already request retry=True) actually
        # retry, matching stock's per-frame retry budget. The open serial_485.send_with_response
        # does `tries = 3 if retry else 1` so retry=True yields 3 attempts on the open transport;
        # the stock .so's get_response honors its own retries_en the same way. Self-tx echo + the
        # (addr,func) match key (serial_485 FIX #2) mean a stale/duplicate reply cannot cross-wire
        # the waiter, so retries are safe.
        hdl = getattr(bus, '_serial', None)
        if hdl is not None and hasattr(hdl, 'get_response'):
            return hdl.get_response(payload, float(timeout), addr, func, bool(retry))
        return bus.cmd_send_data_with_response(payload, timeout, bool(retry))

    def _broadcast_wake(self):
        # CONFIRMED 2026-06-26 (stock_motor.log:91): stock motor_init's first bus frame is the
        # broadcast read-addr f7 ff 04 00 0e 01 <crc>, sent ONCE before any directed servo read.
        # It returns no reply (recv_result:None); the directed 0x81/0x82 reads only answer AFTER
        # it. Fire it the same way stock does -- via the normal request path (works on BOTH the
        # stock serial_485.so and open serial_485.py) but with NO retry and a short timeout, since
        # a broadcast yields no reply and must not stall the boot probe. Return value is ignored.
        bus = self._bus()
        if bus is None:
            return
        payload = bytes([BROADCAST_ADDR, 0x04, STATUS_OK, FUNC_READ_ADDR, BROADCAST_WAKE_DATA])
        try:
            # Route through _bus_request (get_response on the stock .so) so the wake actually
            # sends and the no-reply broadcast returns at the timeout instead of hanging.
            self._bus_request(bus, payload, BROADCAST_ADDR, FUNC_READ_ADDR, _to_s(TIMEOUT_SHORT_TIME_MS))
        except Exception:
            logging.exception("motor_control: broadcast wake send failed")
        logging.info("motor_control: sent broadcast wake ff 04 00 0e 01 (stock motor_init frame 1)")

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
        """func 0x06/APPLY -> commit the swept params. True on the servo's apply-ack.

        The apply reply is f7 <addr> 04 00 06 01 <crc>: the ack data byte is resp[5] == 0x01;
        the trailing 0x21 ('!') seen in the capture is resp[6] = the CRC trailer, NOT the ack
        (verified against the frame layout). The original resp[5] == 0x01 check was already
        correct -- keep it, addr-matched. Verification-only; does not touch the 06 03 apply frame."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_LONG_TIME_MS)    # confirmed: commit is a longer op
        resp = self._send(addr, FUNC_PARAM, [PARAM_APPLY], timeout=timeout, retry=True)
        # ACK TIGHTENED (2026-07-03, finish-line review): the old check accepted ANY (addr, 0x06)
        # frame whose resp[5] happened to be 0x01 -- with ~430 dead frames per lossy sweep, a late
        # int16 read/write echo (e.g. 0xad protect_en=1) could be mis-credited as the commit ack.
        # Require the exact stock ack shape f7 <addr> 04 00 06 01 <crc>: len byte 0x04, func 0x06,
        # ack data 0x01 (wire-confirmed 2026-07-02 stock LA: X 62.8582, Y 64.2893).
        return bool(resp and len(resp) >= 7 and resp[1] == addr and resp[2] == 0x04
                    and resp[4] == FUNC_PARAM and resp[5] == 0x01)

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

    def read_protection(self, addr, timeout=None, retry=True):
        """func 0x0C [0x0B] -> 8-byte protection block; all-zero = no fault.  (CONFIRMED)

        retry defaults True (existing callers keep the transport retry); the boot-parity
        read passes retry=False to match stock's single-shot discipline there."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_LONG_TIME_MS)    # confirmed: block read = longer op
        resp = self._send(addr, FUNC_BLOCK_READ, [PROTECT_BLOCK], timeout=timeout, retry=retry)
        if resp and len(resp) >= 7 and resp[1] == addr and resp[4] == FUNC_BLOCK_READ:
            return bytes(resp[5:-1])
        return None

    def _send_blind(self, addr, func, data=()):
        # Fire-and-forget frame: no reply is expected ON THE STOCK WIRE (e.g. the boot 0c05,
        # which stock sends per motor and the servo never answers). Uses the transport's
        # no-waiter send path (cmd_485_send_data), which still arms the half-duplex echo
        # guard so the Hi's own TX echo is dropped, not mis-delivered to a later waiter.
        #
        # BUS-LOCK (reviewer MED-1): cmd_485_send_data writes WITHOUT taking the transport's
        # half-duplex bus_lock (only send_with_response does). The one live caller is the
        # boot-parity block inside the bus_owned motor window, where nothing else transacts,
        # but a future caller outside that window could collide with an in-flight waiter's
        # exchange. Take the open transport's greenlet mutex when reachable (stock .so path
        # has no such handle; there this stays boot-window-only by contract).
        bus = self._bus()
        if bus is None or func is None:
            return
        payload = bytes([addr, len(data) + 3, STATUS_OK, func]) + bytes(data)
        lock = getattr(getattr(bus, 'hdl', None), 'bus_lock', None)
        try:
            if lock is not None:
                with lock:
                    bus.cmd_485_send_data(payload)
            else:
                bus.cmd_485_send_data(payload)
        except Exception:
            logging.exception("motor_control: blind send 0x%02x func 0x%02x failed", addr, func)

    # ---- cutter-cal bus primitives (func 0x11 stall-mode arm, protection poll) ----
    def set_stall_mode(self, addr, mode, retry=False, timeout=None):
        """Set the FOC servo's stall-detect mode over 485 (func 0x11, data [mode]); echo-verified.

        VALUE SEMANTICS (RE-CORRECTED 2026-06-30 against the fresh byte-identical stock
        cut-cal sweep 2026-06-30-fullsweep + the independent binary decode; the prior
        "0x01 arms cut-cal / 0x03 is a post-stall tail" docstring conflated cut-cal with
        G28 homing and was WRONG -- decode doc section 5 disambiguates them definitively):
          0x01 = ENTER / ARM the sensorless stall-detect for **G28 HOMING** (X AND Y).
                 Wire: `f7 81 04 00 11 01 1d`, stock log
                 "stall mode change motor81: send:0x01 recv:0x01". This is the HOMING path,
                 NOT cut-cal.
          0x03 = ENTER / ARM the sensorless stall-detect for **CUT-CAL** (X 0x81 ONLY).
                 Wire: `f7 81 04 00 11 03 13`, stock log
                 "set_stall_mode motor_81: send:0x03 recv:0x03". This is what
                 MOTOR_CHECK_CUT_POS arms; Y is never armed in cut-cal.
          0x02 = EXIT / disarm (BOTH paths). Wire: `f7 81 04 00 11 02 14`, stock log
                 "...send:0x02 recv:0x02".
        The device echoes the requested mode byte back; we treat the echo as the ack.

        Returns True iff the servo echoed back the requested mode byte (stock echo-verify
        semantics, decode doc section 4 strings); False otherwise.

        SINGLE-SHOT DEFAULT (2026-07-03, B1 A2 + LA-backed): stock dispatches EVERY 0x11 frame
        single-shot and the servo echoes in 105-230 us (la-stock-07-03 captures 02/03/05: 12/12
        exchanges, zero retries, zero misses; the OPEN arm is also echoed on the wire in ~200 us,
        la-openstack-20260702 cutcal/cutcal2). The old retry=True x 2.0 s produced an 8 s line-hold
        per missed echo -- the exact retry-hammer B1_FIX_DESIGN forbids. Callers that genuinely
        want the transport retry can pass retry=True."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_SHORT_TIME_MS)   # stock give-up is ~53 ms; 50 ms class
        resp = self._send(addr, FUNC_STALL, [mode & 0xFF],
                          timeout=timeout, retry=retry)
        if resp and len(resp) >= 6 and resp[1] == addr and resp[4] == FUNC_STALL:
            echo = resp[5]
            ok = (echo == (mode & 0xFF))
            logging.info("motor_control: set_stall_mode 0x%02x send:0x%02x recv:0x%02x %s",
                         addr, mode & 0xFF, echo, "OK" if ok else "MISMATCH")
            return ok
        logging.warning("motor_control: set_stall_mode 0x%02x send:0x%02x recv:None (no echo)",
                        addr, mode & 0xFF)
        return False

    def check_protection_code(self, addr, timeout=None):
        """Fast read of the FOC servo's protection/error state (the cut-loop's stall signal).
        Returns the protection block bytes (truthy on a trip), b'' for a clean/all-zero read,
        or None on no response. In cut-stall mode (armed via set_stall_mode 0x03) the servo
        trips its internal protection on contact with the cutter post; the open port has no
        numeric threshold to compare (the sensitivity lives in the FOC sysparams
        param_stall_cur_A / param_stall_pos_err_rad, written to servo flash -- decode doc
        section 3). We treat ANY non-zero protection block as 'tripped'.

        Mechanism = the stock check_protection_code read primitive (decode doc section 5,
        body @0xa02e0): it reads the servo response; in cut-mode it returns the code to the
        loop without pausing. We reuse the confirmed func 0x0C [0x0B] protection block read as
        the underlying wire read (read_protection), which is the same 8-byte protection block
        the servo exposes; a fast TIMEOUT_SHORT_TIME_MS keeps the poll tight."""
        if timeout is None:
            timeout = _to_s(TIMEOUT_SHORT_TIME_MS)   # fast poll for the push loop
        blk = self.read_protection(addr, timeout=timeout)
        if blk is None:
            return None
        return blk if any(blk) else b''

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
        # OWN THE BUS ALONE for the motor window (B1, 2026-06-30). Set the ownership flag FIRST so
        # box.py's _deferred_probe 0x0a scan defers immediately, then run the whole motor sequence
        # under try/finally so bus_owned is GUARANTEED cleared even on an exception -- an unhandled
        # error must never leave the box gated forever. The window is now bounded (stock micro-
        # sequence, a few attempts), so nothing waits on it for long.
        self.bus_owned = True
        try:
            self._run_ready_io_sequence()
        finally:
            self.bus_owned = False
        # CFS-CONNECT FIX (2026-06-08): emit auto_addr:start now that the motor window is done and
        # bus_owned is cleared. auto_addr._on_auto_addr_start binds serial_485 then defers its enroll
        # via register_callback; box.py's _on_auto_addr_start_probe waits BOX_CONNECT_GATE_DELAY after
        # this before its 0x0a scan. Both the ownership gate AND this event now agree: no box bus
        # traffic until the motor probe + configure finish. ONE-SHOT (gated by _ready_io_started).
        self.printer.send_event('auto_addr:start')
        return self.reactor.NEVER

    def _run_ready_io_sequence(self):
        # STOCK ENUMERATE MICRO-SEQUENCE (B1, 2026-06-30, STOCK_DECODE_FIX_PLAN RANK 3 + the
        # configure-transport decode). Stock reaches BOTH servos on a CLEAN bus first try, every
        # boot, ZERO timeouts (X 52/52, Y 51/51). The fix is PHASING (own the bus, above) + matching
        # stock's tight ordering here, NOT a longer retry loop (the old 22s-per-motor grind itself
        # starved the bus and never let Y catch a clean window). Per wake we read X THEN Y in ONE
        # sequence off ONE broadcast:
        #   broadcast  ff 04 00 0e 01   (wake, no reply)
        #   +0.180 s   directed X read  81 04 00 0e 02
        #   +0.070 s   directed Y read  82 04 00 0e 02
        #   +0.835 s   system settle    (before the per-idx configure sweep)
        # Inter-frame cadence ~20ms is handled inside read_addr/_settle. Bounded to a few attempts
        # for a cold/contended bus: on a clean bus both answer on attempt 1; a genuinely-silent servo
        # (a real STEP/DIR sub like the S42C) falls through all attempts and degrades to STEP/DIR.
        PROBE_ATTEMPTS = 4
        addrs = [m['addr'] for m in self.motors]
        answered = {}                               # addr -> True once it answers (read once)
        for attempt in range(PROBE_ATTEMPTS):
            if len(answered) >= len(addrs):
                break
            # ONE broadcast wake per attempt, then the directed reads with the stock 180/70 gaps.
            self._broadcast_wake()
            first = True
            for m in self.motors:
                if m['addr'] in answered:
                    continue
                # 0.180 before the FIRST directed read of the sweep, 0.070 between subsequent reads.
                self.reactor.pause(self.reactor.monotonic() + (0.180 if first else 0.070))
                first = False
                got = self.read_addr(m['addr'])
                if got is not None:
                    answered[m['addr']] = True
                    logging.info("motor_control: %s (0x%02x) answered on RS485 (attempt %d/%d)",
                                 m['name'], m['addr'], attempt + 1, PROBE_ATTEMPTS)
            if len(answered) >= len(addrs):
                break
            # Short inter-attempt gap before re-waking on a cold/contended bus (bounded loop).
            self.reactor.pause(self.reactor.monotonic() + 0.070)
        self.present = [m for m in self.motors if m['addr'] in answered]
        for m in self.motors:
            if m['addr'] not in answered:
                logging.warning("motor_control: %s (0x%02x) silent on RS485 after %d clean-bus "
                                "attempts -> skipping (running as STEP/DIR, e.g. S42C)",
                                m['name'], m['addr'], PROBE_ATTEMPTS)
                self.gcode.respond_info("motor_control: %s not on RS485 - skipped" % m['name'])
        # BOOT-PARITY (H6, 2026-07-03): stock's post-enumerate frame class, byte-spec'd from the
        # stock coldboot LA (la-openstack-20260702 decoded/coldboot.frames.tsv t=60.63-60.79):
        #   81 0c 0b -> 8B all-zero reply   (+18 ms after Y's enumerate reply)
        #   82 0c 0b -> 8B all-zero reply   (+20 ms)
        #   81 0c 05 -> NO reply (blind)    (+21 ms)
        #   82 0c 05 -> NO reply (blind)    (+107 ms; we use the same ~20 ms settle cadence,
        #                                    divergence noted -- the long gap looks incidental)
        # The open port omitted this entire class (finish-line review H6). The 0b read is
        # single-shot per stock discipline (a miss logs and moves on; boot must not stall on
        # it); 0c05 is a true fire-and-forget. Block 0x05's meaning is undecoded -- it is
        # replicated because stock emits it every boot, per replicate-stock-exactly.
        for m in self.present:
            self._settle()
            blk = self.read_protection(m['addr'], timeout=_to_s(TIMEOUT_SHORT_TIME_MS),
                                       retry=False)
            if blk is None:
                logging.warning("motor_control: boot 0c0b read %s (0x%02x): no reply",
                                m['name'], m['addr'])
            elif any(blk):
                logging.warning("motor_control: boot 0c0b read %s (0x%02x): NON-ZERO %s",
                                m['name'], m['addr'], blk.hex(' '))
            else:
                logging.info("motor_control: boot 0c0b read %s (0x%02x): clean",
                             m['name'], m['addr'])
        for m in self.present:
            self._settle()
            self._send_blind(m['addr'], FUNC_BLOCK_READ, [0x05])
            logging.info("motor_control: boot blind 0c05 sent to %s (0x%02x)",
                         m['name'], m['addr'])
        # F4 (configure-algo decode sec5-6): stock inserts a settle between the enumerate/
        # block-read phase and the per-idx configure sweep (the wire showed the gap, distinct
        # from the 20ms per-frame cadence; 637 ms on the 2026-07-02 stock coldboot, ~835 ms on
        # the 2026-06-28 capture -- stock itself varies; we keep 835 ms). Let the servos +
        # half-duplex bus settle once before the sweep so the first per-idx reads land cleanly.
        if self.present:
            self.reactor.pause(self.reactor.monotonic() + 0.835)
        for m in self.present:
            self._configure_motor(m)
        self.is_ready = True
        self.gcode.respond_info("All motors are normal" if self.present
                                else "motor_control: no RS485 motors (all STEP/DIR)")

    def _decode_param(self, raw, is_int):
        if raw is None:
            return None
        if is_int and len(raw) >= 2:
            return struct.unpack('<h', raw[:2])[0]
        if len(raw) >= 4:
            return struct.unpack('<f', raw[:4])[0]
        return raw[0] if raw else None

    # Inter-frame settle for the configure sweep. Stock paces the whole motor_init sweep as one
    # tight C-serialqueue block (median ~19ms between directed frames on a 230400 8N1 half-duplex
    # bus). The open fires read/decode/compare/write back-to-back with no gap, so the next TX can
    # step on the slave's line-turnaround/reply window -> a missed reply that (without retry) was
    # lost. A small reactor pause between transactions gives the transceiver direction-flip and the
    # slave's reply time to settle, matching stock's cadence. RAISED 8ms -> 20ms (2026-06-29, F4 /
    # motor_control_wrapper.configure-algo.cython-api.md sec5-6): the LIVE 2026-06-28 stock connect
    # capture measured the sweep at MEDIAN 19ms (min 16, max 41) with 0 missed replies across ~120
    # frames; 8ms was under that and still stepped on the slave's TX->RX line turnaround on a
    # contended half-duplex bus (X ~5/10, Y ~0/10 reads). 20ms reproduces stock's measured cadence.
    _FRAME_SETTLE_S = 0.020

    def _settle(self):
        try:
            self.reactor.pause(self.reactor.monotonic() + self._FRAME_SETTLE_S)
        except Exception:
            pass

    def _configure_motor(self, m):
        # Real FOC param push, driven by the validated idx<->name map. Replicates stock motor_init:
        # for each cfg param, READ the servo's current value; if it differs, WRITE the cfg value;
        # then APPLY. Gated behind [motor_control] push (default ON since the 2026-06-18 capture
        # wire-validated the idx->name map for both X 0x81 and Y 0x82). Only params that DIFFER from
        # the servo's current value are written, so on a matching board this is a no-op plus apply;
        # set push:0 to keep the flashed tune untouched.
        #
        # *** 2026-06-28 RELIABILITY FIXES baked into the loop ***
        #  - The gating READ now retries (read_param already passes retry=True; with the
        #    _bus_request retry fix that is now honored). A missed gating read no longer
        #    nondeterministically flips skip-vs-write boot-to-boot.
        #  - A small inter-frame settle (_settle) paces the sweep like stock's serialqueue so the
        #    next TX does not collide with the slave's reply on this half-duplex bus.
        #  - Encoding is unchanged and matches the wire: INT_PARAMS (incl 0xAD protect_en, 0xCC
        #    char_cmd_support, 0xC8 subdivision...) are written as int16-LE (frame len 0x07), all
        #    others as float32-LE (frame len 0x09). Verified against the stock write set:
        #    81 07 00 06 01 ad 01 00 (int16) vs 81 09 00 06 01 46 00 00 c8 42 (float32).
        #  - The PARAM_MAP / INT_PARAMS are intentionally NOT changed: reading the file + the stock
        #    wire both confirm 0xAD=protection_param_protect_en and 0xCC=cmd_int_param_char_cmd_support
        #    are byte-correct, and stock writes 0xAD (int16 1) but only READS 0xCC. The earlier
        #    0xAD<->0xCC transposition hypothesis is disproven; no map edit is warranted.
        if not self.push:
            # push:0 leaves the flashed tune UNVERIFIED, so m['configured'] stays False and
            # the 0x11 stall arms stay gated (STALL-GATE). Deliberately conservative while
            # the bus collision is live; revisit once the sweep verifies clean end-to-end.
            logging.info("motor_control: %s present (0x%02x); keeping board's flashed FOC tune "
                         "(set [motor_control] push:1 to re-push from cfg); stall arms stay "
                         "gated (unverified tune)", m['name'], m['addr'])
            return
        written = 0
        skipped = 0
        unmapped = []      # cfg options with no PARAM_MAP index (should be empty after the case fix)
        read_miss = []     # idx whose gating read got no reply (we still write the cfg value)
        write_fail = []    # idx whose write got no reply -> param state UNCONFIRMED on the servo
        for opt, want in m['params'].items():
            base = opt.split('_', 1)[1] if (opt.startswith('x_') or opt.startswith('y_')) else opt
            idx = NAME_TO_IDX.get(base.lower())
            if idx is None:
                unmapped.append(base)
                continue
            is_int = idx in INT_PARAMS
            # READ current (retry-backed now); pace before the read.
            self._settle()
            cur = self._decode_param(self.read_param(m['addr'], idx), is_int)
            if cur is None:
                read_miss.append(idx)
            if cur is not None and abs(float(cur) - float(want)) <= max(1e-3, abs(float(want)) * 0.01):
                skipped += 1
                continue                                  # already at desired value -> skip (like stock)
            # WRITE (retry-backed via write_param); pace before the write.
            val_b = self.i16(want) if is_int else self.f32(want)
            self._settle()
            if self.write_param(m['addr'], idx, val_b) is not None:
                written += 1
            else:
                write_fail.append(idx)
        # APPLY WITH BOUNDED RETRY (B1, 2026-06-30, STOCK_DECODE_FIX_PLAN RANK 3 point 3): stock's
        # func 0x06 sub-0x03 apply commits the swept params; the reply f7 <addr> 04 00 06 01 <crc>
        # (resp[5]==0x01) is the commit-success ack. A swept-but-UNAPPLIED servo silently keeps its
        # old flashed tune -- configure did nothing. Treat a missing/failed apply ack as a RETRY
        # condition, never a silent apply=False. Bounded (APPLY_RETRIES) so a genuinely-unresponsive
        # servo cannot spin here; each attempt is paced by _settle so the commit lands on a clean
        # line-turnaround. apply_params already uses the long (2000ms) commit timeout + transport retry.
        APPLY_RETRIES = 3
        applied = False
        for att in range(APPLY_RETRIES):
            self._settle()
            applied = self.apply_params(m['addr'])
            if applied:
                break
            logging.warning("motor_control: %s (0x%02x) apply commit not acked "
                            "(attempt %d/%d) -- retrying", m['name'], m['addr'],
                            att + 1, APPLY_RETRIES)
        # SWEEP ACCOUNTING (2026-07-03, finish-line review G2): the old summary line hid a mostly-
        # dead sweep behind "re-pushed N + apply=True" (2026-07-01 boot: 42 params failed BOTH the
        # read and the write yet the log read as success). Every non-confirmed param is now named.
        total = len(m['params'])
        confirmed = written + skipped
        # STALL-GATE input: configured == every cfg param confirmed on the servo (written or
        # matched -- a read-miss that was then successfully written counts via `written`) AND
        # the apply committed. Anything less leaves the stall subsystem's params unknown, so
        # the 0x11 arms stay gated for this motor.
        m['configured'] = bool(applied and not write_fail and not unmapped
                               and confirmed == total)
        logging.info("motor_control: %s (0x%02x) FOC sweep: %d cfg params -> %d verified-ok, "
                     "%d written, %d read-miss, %d write-fail, %d unmapped, apply=%s, "
                     "configured=%s",
                     m['name'], m['addr'], total, skipped, written,
                     len(read_miss), len(write_fail), len(unmapped), applied,
                     m['configured'])
        if write_fail or (confirmed < total - len(unmapped)):
            logging.warning("motor_control: %s (0x%02x) FOC sweep UNCONFIRMED for %d of %d params "
                            "(write-fail idx: %s; read-miss idx: %s)%s -- the servo may be running "
                            "a PARTIAL tune; do not trust the sweep until these are zero",
                            m['name'], m['addr'], total - len(unmapped) - confirmed,
                            total - len(unmapped),
                            ' '.join('0x%02x' % i for i in write_fail) or '-',
                            ' '.join('0x%02x' % i for i in read_miss) or '-',
                            (' (unmapped cfg options: %s)' % ','.join(unmapped)) if unmapped else '')
        if not applied:
            logging.warning("motor_control: %s (0x%02x) FOC apply UNCOMMITTED after %d attempts -- "
                            "servo keeps its previously-flashed tune", m['name'], m['addr'],
                            APPLY_RETRIES)

    # ---- gcode handlers ----
    def cmd_MOTOR_READ_ADDR(self, gcmd):
        num = gcmd.get_int('NUM', 1)
        a = self.read_addr(num_to_addr(num))
        gcmd.respond_info("MOTOR_READ_ADDR NUM=%d -> %s"
                          % (num, ('0x%02x' % a) if a is not None else 'NO RESPONSE'))

    def cmd_MOTOR_STALL_MODE(self, gcmd):
        # REAL 0x11 FRAMES (2026-07-03, wire-backed; was a deliberate no-op). Stock's G28 sends
        # stall arm `11 01` to X then Y (~19 ms apart) at homing start and disarm `11 02` X then Y
        # (~46 ms apart) at homing end, each echoed by the servo in 105-230 us (la-stock-07-03
        # captures 02 + 05; also every klippy fullsweep G28). The old no-op removed this whole
        # stock frame class (finish-line review H6), and stock NEVER fires the cutter-cal `11 03`
        # as the boot's first 0x11 traffic -- restoring the G28 cycle is both wire parity and the
        # test of the suspected firmware ordering gate on func 0x11.
        #
        # SEPARABLE-BY-DESIGN: we send the stock frames but keep homing on the physical endstops
        # (no stall endstop is registered, so the homing.py stall-endstop bool bug stays
        # sidestepped). Single-shot per stock discipline; a missing echo is LOGGED, never raised:
        # homing must not abort because a servo echo was lost (stock does not gate on it either).
        mode = gcmd.get_int('DATA', 2)
        if mode not in (1, 2, 3):
            # Tolerate-and-log, never raise: this fires inside the G28 macro chain, and aborting a
            # homing move over a stray DATA value would be worse than skipping the wire frames
            # (the old no-op accepted anything).
            logging.warning("MOTOR_STALL_MODE DATA=%d not a stock mode (1/2/3) -> no frames", mode)
            return
        if not self.present:
            logging.info("MOTOR_STALL_MODE DATA=%d: no RS485 motors present -> no frames", mode)
            return
        # STALL-GATE (2026-07-03): arm (1 and 3) only motors whose FOC sweep VERIFIED
        # (m['configured']); the disarm (2) always sends -- a servo must never be left armed
        # because our bookkeeping says it "wasn't" (stock also disarms unconditionally at G28
        # end, and a disarm to an unarmed servo is a harmless echo). Wire-backed reason:
        # arming 11 01 on an unconfigured servo made it stream 11 01 at ~2 kHz for the whole
        # G28 move (cal-09: 24,976 frames, ~60% bus) where stock is silent between arm and
        # disarm. Gate until the sweep verifies clean.
        targets, gated = [], []
        for m in self.present:
            if mode == 2 or m.get('configured'):
                targets.append(m)
            else:
                gated.append(m)
        for m in gated:
            logging.info("MOTOR_STALL_MODE DATA=%d: %s (0x%02x) FOC sweep unverified -> "
                         "arm gated (no frame)", mode, m['name'], m['addr'])
        results = []
        for i, m in enumerate(targets):
            if i:
                # stock inter-motor gap: ~19 ms on the arm, ~46 ms on the disarm; one settle tick
                self._settle()
            ok = self.set_stall_mode(m['addr'], mode)     # single-shot, 50 ms class timeout
            results.append("%s(0x%02x)=%s" % (m['name'], m['addr'], "ok" if ok else "NO-ECHO"))
        logging.info("MOTOR_STALL_MODE DATA=%d -> %s%s", mode,
                     " ".join(results) if results else "(no eligible motors)",
                     (" [gated: %s]" % ",".join(m['name'] for m in gated)) if gated else "")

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

    # ---- cutter-position calibration (MOTOR_CHECK_CUT_POS) ----
    # !!! HARDWARE-PENDING / SUPERVISED-TEST-REQUIRED !!!
    # This command deliberately RAMS the X carriage into the cutter post and uses the X FOC
    # servo's internal stall/over-current protection (armed in mode 0x03) as the contact
    # detector. There is NO software force/current threshold in the open port -- the trip
    # sensitivity lives in the FOC servo firmware (param_stall_cur_A / param_stall_pos_err_rad,
    # decode doc section 3). RUN THIS ONLY WITH AN OPERATOR WATCHING, A HAND ON THE E-STOP, AND
    # AFTER CONFIRMING THE CUTTER POST IS PRESENT AND THE BED IS CLEAR. A mis-set FOC stall
    # param could let X grind without tripping; the bounded loop below hard-caps the travel at
    # check_cut_pos_x_max so it cannot run open-ended, but the first physical test must be
    # supervised. Per decode doc section 2 + 2026-06-25 stock capture (09_cuttercal.log:7471-7531).
    #
    # PORT NOTE (re-derived 2026-06-30 to match STOCK EXACTLY -- supersedes the 2026-06-28 note,
    # which was "corrected" in the WRONG direction toward the G28 homing path):
    # STOCK cut-cal (decode doc stock-decode-2026-06-30/cutter-cal.decode.md, 6 byte-identical runs
    # + the independent binary decode) does this and ONLY this on the motor bus:
    #   SET_VELOCITY_LIMIT ACCEL=25000 ACCEL_TO_DECEL=25000   (save+restore around it)
    #   G1 X{pre_cut_pos_x=240} F6000 ; G1 Y200 F8000  (Y200 is a LITERAL clear move) ; M400
    #   arm  f7 81 04 00 11 03  (set_stall_mode 0x03, X 0x81 ONLY -- Y is NEVER armed in cut-cal)
    #   G1 X{check_cut_pos_x_max=280} F5000              (the push -- NON-BLOCKING, no M400 yet)
    #   poll check_protection_code(0x81) until the servo's own FOC protection trips (contact)
    #   detected = check_cut_pos_x_max(280) + cut_pos_offset(-0.4) = 279.6  (CONFIG-DERIVED,
    #       NOT the realized toolhead halt X); assert <= position_max_cut_x(285)
    #   save cut_pos_x = 279.60  (stock: SAVE_CONFIG [box]; open: SAVE_VARIABLE -- key298 workaround)
    #   exit f7 81 04 00 11 02  (set_stall_mode 0x02, X ONLY) -- exactly ONE exit, no 0x03 tail
    # The physical stop is BY THE SERVO: its FOC over-current/stall protection trips on cutter
    # contact and HOLDS X. The host drives NO endstop / trsync / manual_home. There is no software
    # force/current threshold in the open port -- the trip sensitivity lives in the FOC servo
    # firmware (param_stall_cur_A / param_stall_pos_err_rad, decode doc section 3).
    # !!! RUN THIS ONLY WITH AN OPERATOR WATCHING, A HAND ON THE E-STOP, AFTER CONFIRMING THE
    #     CUTTER POST IS PRESENT AND THE BED IS CLEAR. A mis-set FOC stall param could let X grind
    #     without tripping; the ~90s wall budget below hard-caps the loop so it cannot run
    #     open-ended, but the first physical test must be supervised.
    # ACCEL=25000 is stock (.so SET_VELOCITY_LIMIT literal), not a custom value; kept.

    def cmd_MOTOR_CHECK_CUT_POS(self, gcmd):
        th  = self.printer.lookup_object('toolhead')
        box = self.printer.lookup_object('box', None)
        if box is None:
            raise gcmd.error("MOTOR_CHECK_CUT_POS: [box] not loaded; cannot read cut rail config.")

        # X FOC servo addr (0x81). Require it actually present on RS485 -- stock arms its FOC
        # stall mode over 485, so an absent X servo (STEP/DIR substitute) cannot reproduce the
        # stock routine. Refuse rather than ram blind. (Y 0x82 is NEVER touched in cut-cal.)
        x_addr = num_to_addr(1)   # 0x81
        xm = next((m for m in self.present if m['addr'] == x_addr), None)
        if xm is None:
            raise gcmd.error(
                "MOTOR_CHECK_CUT_POS: X FOC servo (0x%02x) not present on RS485 -- cutter-cal "
                "needs the servo's stall-detect; aborting (no blind ram)." % x_addr)
        # STALL-GATE (2026-07-03): the 0x03 cut-stall trip depends on the FOC stall params
        # (param_stall_mode/cur_A/pos_err_rad) the sweep writes. When the sweep could not
        # verify them, the servo runs its power-on stall config and demonstrably never trips
        # (cal-09: 182 clean polls into the stopper, then "stall param too high"). Refuse
        # up front -- a fail-safe, NOT a targeted pre-cal param write (that band-aid would
        # mask the sweep failure the project is actually fixing).
        if not xm.get('configured'):
            raise gcmd.error(
                "MOTOR_CHECK_CUT_POS: X FOC sweep did not verify the servo's stall params "
                "(see 'FOC sweep ... configured=False' in klippy.log) -- the cut-stall trip "
                "cannot be trusted; fix the sweep first. Aborting (no blind ram).")

        # ---- read config (push target + pre-position from [box]; offset + ceiling from us) ----
        push_target = box._pf('check_cut_pos_x_max')   # 280.0 ([box]) -- the push target
        pre_x       = box._pf('pre_cut_pos_x')          # 240.0 ([box])
        if push_target is None or pre_x is None:
            raise gcmd.error("MOTOR_CHECK_CUT_POS: need [box] check_cut_pos_x_max and pre_cut_pos_x.")
        offset  = self.cut_pos_offset                   # -0.4 ([motor_control])
        pos_max = self.position_max_cut_x               # 285.0 reject ceiling
        if not (pre_x < push_target <= pos_max):
            raise gcmd.error(
                "MOTOR_CHECK_CUT_POS: bad cut rail config: need pre_cut_pos_x(%.2f) < "
                "check_cut_pos_x_max(%.2f) <= position_max_cut_x(%.2f)."
                % (pre_x, push_target, pos_max))
        # CONFIG-DERIVED result (decode doc section 2 step 6 + section 6): stock saves
        # check_cut_pos_x_max + cut_pos_offset, NOT the realized toolhead halt X. Compute it up
        # front so the reject ceiling is checked before any motion is committed.
        cut_pos = push_target + offset                  # 280.0 + (-0.4) = 279.6

        gcmd.respond_info(
            "MOTOR_CHECK_CUT_POS: HARDWARE-PENDING / SUPERVISED. Arming X FOC cut-stall (0x03) on "
            "0x%02x X-ONLY, then a non-blocking G1 X%.2f F5000 push while polling "
            "check_protection_code(0x%02x) for the servo's own contact trip. Result is "
            "config-derived (%.2f + %.2f = %.2f). Single 0x02 exit at the end. Hand on the E-stop."
            % (x_addr, push_target, x_addr, push_target, offset, cut_pos))

        # 1. save accel limits to restore, then apply the STOCK literal ACCEL=25000 ACCEL_TO_DECEL=25000
        #    (.so SET_VELOCITY_LIMIT -- this is stock, NOT a custom value).
        saved_accel = th.get_max_accel()
        try:
            saved_decel = th.get_max_accel_to_decel()
        except AttributeError:
            # newer Klipper folded accel_to_decel into a single limit; fall back to accel.
            saved_decel = saved_accel
        self.gcode.run_script_from_command(
            "SET_VELOCITY_LIMIT ACCEL=25000 ACCEL_TO_DECEL=25000")

        armed_x = False
        # ~90s wall budget: a cold FOC seek from far can take ~58s (decode doc section 2, 8);
        # this hard-caps the poll so a mis-set stall param cannot let X grind open-ended.
        wall_budget_s = gcmd.get_float('TIMEOUT', 90.0, above=1.0, maxval=180.0)
        try:
            # 2. PRE-POSITION (decode doc section 2 / F5): G1 X{pre_cut_pos_x} F6000 then a LITERAL
            #    G1 Y200 F8000 clear move (Y200 is stock's literal, NOT pre_cut_pos_y), then M400.
            self.gcode.run_script_from_command("G90")
            self.gcode.run_script_from_command("G1 X%.2f F6000" % pre_x)
            self.gcode.run_script_from_command("G1 Y200 F8000")
            self.gcode.run_script_from_command("M400")

            # 3. ARM the FOC cut-stall detect: func 0x11 data 0x03 (CUT-CAL), X (0x81) ONLY.
            #    Expect echo 0x03 (f7 81 04 00 11 03 13). Y is NEVER armed in cut-cal.
            #    RUNTIME BUS QUIESCE (2026-06-30, B1 runtime half): the arm echo was starved by the
            #    auto_addr fe..a1 scan hogging the shared 0xF7 bus (recv:None). Own the bus for JUST
            #    this echo-critical command -- auto_addr._process_loop defers while bus_owned is set.
            #    Scoped to the arm ONLY (not the whole cut-cal) so the box's 0xa2 keepalive is not
            #    paused long enough to drop the CFS offline; bus_owned is cleared in a finally.
            self.bus_owned = True
            try:
                # RETRY CUSHION (2026-07-03 review M1): the arm is echo-critical (no echo = abort),
                # so keep the transport retry until the RX fix is hardware-proven -- but on the new
                # 50 ms class timeout that is 5 tries in ~250 ms, not the old 5 x 2 s line-hold.
                # Stock is single-shot (LA-proven); drop retry=True here once the sweep runs clean.
                armed = self.set_stall_mode(x_addr, 0x03, retry=True)
            finally:
                self.bus_owned = False
            if not armed:
                raise gcmd.error("MOTOR_CHECK_CUT_POS: failed to arm cut-stall mode 0x03 on X "
                                 "(0x%02x) -- servo did not echo; aborting." % x_addr)
            armed_x = True

            # 4. NON-BLOCKING push toward the target. run_script_from_command queues G1 and returns
            #    immediately (the toolhead flush timer starts the move within the buffer time); we do
            #    NOT M400 here so the poll loop below can run while the queued move flushes/progresses.
            self.gcode.run_script_from_command("G1 X%.2f F5000" % push_target)

            # 4b. POST-ARM SETTLE (2026-06-30): stock waits ~0.8s between the 0x03 arm echo and its
            #     first check_protection_code (run #1: arm 16:34:20.280 -> poll 16:34:21.084 = 804ms).
            #     Give the FOC servo that window to shift its control loop into stall-monitoring mode;
            #     polling immediately can read a not-yet-armed protection block and false-trip.
            self.reactor.pause(self.reactor.monotonic() + 0.8)

            # 5. POLL check_protection_code(0x81) until the servo's own FOC protection trips on
            #    cutter contact. Each iteration YIELDS via reactor.pause -- this lets the queued G1
            #    flush and the servo advance -- then reads the protection block. Break on first
            #    non-zero (tripped). If the wall budget expires with no trip -> error, nothing saved.
            deadline = self.reactor.monotonic() + wall_budget_s
            tripped = False
            polls = 0
            while self.reactor.monotonic() < deadline:
                self.reactor.pause(self.reactor.monotonic() + 0.15)   # yield: flush move + servo move
                polls += 1
                prot = self.check_protection_code(x_addr)
                logging.info("MOTOR_CHECK_CUT_POS: motor_x 0x%02x check_protection_code poll %d -> %s",
                             x_addr, polls, (prot.hex(' ') if prot else ('clean' if prot == b'' else 'no-resp')))
                if prot:                                  # non-empty, non-None protection block = trip
                    tripped = True
                    break
            if not tripped:
                raise gcmd.error(
                    "MOTOR_CHECK_CUT_POS: no cutter contact within %.0fs (%d polls) / stall param "
                    "too high -- nothing saved." % (wall_budget_s, polls))

            # 6. Settle the tiny residual queued motion. The servo's own protection has already
            #    physically stopped X at the cutter and HOLDS it; this M400 just flushes the last
            #    fraction of a mm of queued move. It MUST happen before the 0x02 exit (below) so the
            #    servo is not un-protected while the move is still in flight (see CRITICAL note).
            self.gcode.run_script_from_command("M400")

            # 7. CONFIG-DERIVED result (already computed above). Assert <= position_max_cut_x.
            gcmd.respond_info(
                "MOTOR_CHECK_CUT_POS: check_cut_pos_x_max:%.2f cut_pos_offset:%.2f cut_pos:%.2f "
                "position_max_cut_x:%.2f (config-derived, %d polls)"
                % (push_target, offset, cut_pos, pos_max, polls))
            if cut_pos > pos_max:
                raise gcmd.error(
                    "MOTOR_CHECK_CUT_POS: computed cut_pos %.2f > position_max_cut_x %.2f -- "
                    "rejecting (would push past the safe X envelope); nothing saved."
                    % (cut_pos, pos_max))

            # 8. PERSIST via save_variables (NOT SAVE_CONFIG -- a soft restart trips this Hi's
            #    key298 rpi-MCU latch). box._cut_pos_x() reads this save_variable FIRST, then
            #    [box] cut_pos_x, so the value is LIVE immediately with no restart. Stock lands the
            #    same computed value via SAVE_CONFIG [box] cut_pos_x; only WHERE it lands differs,
            #    deliberately, for the key298 workaround. This is the ONE allowed deviation.
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=cut_pos_x VALUE=%.2f" % cut_pos)
            gcmd.respond_info(
                "MOTOR_CHECK_CUT_POS: saved cut_pos_x=%.2f to save_variables (live now, no "
                "restart, no SAVE_CONFIG)." % cut_pos)
        finally:
            # 9. EXIT stall mode: func 0x11 data 0x02 on X ONLY, exactly ONCE. ALWAYS run -- even on
            #    abort, whether or not we reached the arm (armed_x) -- so X is never left armed. This
            #    runs AFTER the M400 (on the trip path), so the move is already settled and the servo
            #    does not un-protect while motion is still in flight (see CRITICAL move-stop note).
            # Quiesce the scan for the exit echo too (same reason as the arm); cleared right after.
            self.bus_owned = True
            try:
                # Same bounded retry cushion as the arm (review M1): the exit must not leave X
                # armed, and 5 x 50 ms is cheap insurance until the RX fix is hardware-proven.
                self.set_stall_mode(x_addr, 0x02, retry=True)
            except Exception:
                logging.exception("MOTOR_CHECK_CUT_POS: failed exit stall mode 0x02 on X")
            finally:
                self.bus_owned = False
            try:
                self.gcode.run_script_from_command(
                    "SET_VELOCITY_LIMIT ACCEL=%.3f ACCEL_TO_DECEL=%.3f"
                    % (saved_accel, saved_decel))
            except Exception:
                logging.exception("MOTOR_CHECK_CUT_POS: failed to restore velocity limit")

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
        # Route through _bus_request (get_response on the stock .so) so a no-reply poke returns at
        # the timeout instead of hanging. notif key (addr,func) from payload[0]/payload[3].
        resp = self._bus_request(bus, payload, payload[0], payload[3], _to_s(TIMEOUT_LONG_TIME_MS))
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
            # STALL-GATE visibility: motors whose FOC sweep verified end-to-end (the 0x11
            # arm eligibility). NOTE 'configured' above predates this and means "listed in
            # cfg" -- kept as-is for any existing consumer; this key is the sweep verdict.
            'stall_verified': [m['name'] for m in self.present if m.get('configured')],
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
