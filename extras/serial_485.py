# serial_485_wrapper.py
# Open-source reimplementation of Creality's serial_485_wrapper.cpython-39.so
# (the RS485 transport for the Creality Hi closed-loop motor + CFS/filament bus).
#
# Drop-in for the stock binary: the existing loader serial_485.py does
#     from .serial_485_wrapper import Serial_485_Wrapper
#     def load_config_prefix(config): return Serial_485_Wrapper(config)
# and the config section is  [serial_485 serial485]  (serial: /dev/ttyS5, baud: 230400).
#
# Reverse-engineered from:
#   - auto_addr_wrapper.py  (pure-Python consumer -> API contract, frame format, CRC)
#   - live klippy.log frames (e.g.  f7 81 04 00 0e 81 00)
#   - serial_485_wrapper.so strings (class/method names, reactor + completion model)
#
# Wire frame (half-duplex, multi-drop):
#     [0xF7][addr][len][status][func][data...][crc]
#       len = len(data) + 3                       # counts status + func + data + crc
#       crc = crc8(poly=0x07, init=0) over [len, status, func, *data]
#   The CALLER passes  data_send = bytes([addr, len, status, func, *data])  (NO head, NO crc).
#   This transport PREPENDS 0xF7 and APPENDS the crc on send, and RETURNS the whole received
#   frame ([head, addr, len, status, func, *data, crc]) -- matching what auto_addr's
#   data_handler() expects (ret[0]=head ... ret[-1]=crc).
#
# Addresses (from auto_addr_wrapper.py): closed-loop motors 0x81-0x84 (X=0x81, Y=0x82),
#   filament boxes 0x01-0x04, belt-tension motors 0x91-0x92; broadcasts 0xFF/0xFE/0xFD/0xFC.
#
# !!! VERIFY ON BENCH:
#   1. RS485 direction (DE/RE). This enables the UART's hardware RS485 mode so RTS auto-
#      toggles the transceiver around each TX. If your transceiver is auto-direction, set
#      `rts_on_send: -1` in the config to skip it. If X (0x81) never answers, this is suspect #1.
#   2. register_response()/add_send_data() exact semantics (only cmd_send_data_with_response is
#      fully confirmed via auto_addr). Refine once motor_control/box usage is wired in.
#
# CHANGELOG (2026-06-06, cre-klipper-bug-hunter, from confirmed cython-api contract):
#   FIX #2  Response correlation now keys on the (addr, cmd) 2-tuple, not function_code, and
#           the in-flight waiter only accepts a frame matching the (addr, cmd) it sent. The
#           old "first frame wins" path let a reply from the WRONG device on the shared
#           half-duplex /dev/ttyS5 satisfy the wrong waiter. Matches the binary's
#           (notifications_addr, notifications_cmd) key. (Serialhdl_485._dispatch /
#           send_with_response; register_response gained an additive `address` filter.)
#   FIX #3  Added klippy:shutdown + klippy:firmware_restart handlers that quiesce the bus
#           (Serialhdl_485.quiesce): sets a shutdown flag so no new traffic starts against a
#           tearing-down reactor, and aborts any pending completion so a parked waiter wakes
#           instead of hanging. Handlers never raise.
#   FIX #1  cmd_send_data_with_response signature INVESTIGATED and intentionally PRESERVED:
#           all real callers (auto_addr_wrapper:434, box:81, motor_control_wrapper:279/499)
#           bind to (data_send, timeout, retry), not the binary's (cmd, notifications,
#           timeout). Divergence documented at the method, not changed. Public API unchanged.
#   M3      Replaced the bus_busy TOCTOU spin-bool with Klipper's greenlet-aware
#           reactor.mutex() (Serialhdl_485.bus_lock) for half-duplex mutual exclusion.
#           Internal only; no public API change.
#   To revert: restore serial_485_wrapper.py.20260606-225252.bak beside this file.
#
# SPDX-License-Identifier: GPL-3.0-or-later
# gitStoneLabs

import logging, os, termios, fcntl, struct

PACK_HEAD   = 0xF7
CRC_POLY    = 0x07
TIMEOUT_MAX = 1.0
READ_CHUNK  = 256

# Linux RS485 ioctl (drivers/tty): put the UART in hardware RS485 mode (RTS = DE).
TIOCSRS485               = 0x542F
SER_RS485_ENABLED        = (1 << 0)
SER_RS485_RTS_ON_SEND    = (1 << 1)
SER_RS485_RTS_AFTER_SEND = (1 << 2)


def crc8(data):
    # CRC-8, poly 0x07, init 0x00, MSB-first, no reflection, no final xor.
    crc = 0
    for b in data:
        crc ^= (b & 0xFF)
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ CRC_POLY) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


class Serialhdl_485:
    # Low-level half-duplex RS485 framing over a tty, driven entirely by the Klipper
    # reactor (single-threaded: a registered fd callback parses incoming frames; a
    # reactor completion delivers the response to the waiting caller).
    def __init__(self, printer, port, baud_const, rts_on_send):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.port = port
        self.baud_const = baud_const
        self.rts_on_send = rts_on_send          # True / False / None(skip)
        self.fd = None
        self.fd_handle = None
        self.rx_buf = bytearray()
        self.pending = None                     # reactor completion awaiting a response frame
        # (addr, cmd) the in-flight waiter expects, so a frame from the WRONG device on the
        # shared half-duplex bus cannot satisfy it. Mirrors the binary's response-match key
        # (notifications_addr, notifications_cmd); see _dispatch / send_with_response.
        self.pending_match = None               # (addr, cmd) or None
        self.response_cbs = []                  # [((addr or None, func or None), callback)]
        # M3: half-duplex mutual exclusion. Replaced the old `bus_busy` TOCTOU spin-bool with
        # Klipper's greenlet-aware reactor.mutex(): a real FIFO lock that yields the greenlet
        # while waiting instead of a check-then-set bool two greenlets could both pass.
        # Purely internal to this handler; no public API change.
        self.bus_lock = self.reactor.mutex()
        self.shutdown = False                   # set by Serial_485_Wrapper._shutdown (quiesce)

    # ---- lifecycle ----
    def connect(self):
        logging.info("Serialhdl_485: opening %s (rts_on_send=%s)", self.port, self.rts_on_send)
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._config_tty(fd)
        self._config_rs485(fd)
        self.fd = fd
        self.fd_handle = self.reactor.register_fd(fd, self._handle_readable)

    def disconnect(self):
        if self.fd_handle is not None:
            self.reactor.unregister_fd(self.fd_handle)
            self.fd_handle = None
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def quiesce(self):
        # FIX #3: stop the bus cleanly on klippy:shutdown / firmware_restart. Sets the
        # shutdown flag so send_with_response refuses to start new traffic or spin
        # reactor.pause, and wakes any greenlet parked in comp.wait by completing the
        # pending completion with None (so it returns rather than hanging on the dead bus).
        # Called from within a shutting-down reactor: must not raise.
        self.shutdown = True
        comp, self.pending = self.pending, None
        self.pending_match = None
        if comp is not None and not comp.test():
            try:
                comp.complete(None)
            except Exception:
                logging.exception("serial_485: error aborting pending on quiesce")

    def _config_tty(self, fd):
        a = termios.tcgetattr(fd)   # [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
        a[0] = termios.IGNPAR                                   # iflag: raw, ignore parity
        a[1] = 0                                                # oflag: raw
        a[2] = (a[2] & ~termios.CSIZE) | termios.CS8 | termios.CREAD | termios.CLOCAL
        a[2] &= ~(termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))
        a[3] = 0                                                # lflag: raw (no echo/canon/sig)
        a[4] = self.baud_const                                  # ispeed
        a[5] = self.baud_const                                  # ospeed
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIOFLUSH)

    def _config_rs485(self, fd):
        if self.rts_on_send is None:
            return
        flags = SER_RS485_ENABLED
        flags |= SER_RS485_RTS_ON_SEND if self.rts_on_send else SER_RS485_RTS_AFTER_SEND
        # struct serial_rs485 { u32 flags; u32 delay_before; u32 delay_after; u32 pad[5]; }
        rs485 = struct.pack("8I", flags, 0, 0, 0, 0, 0, 0, 0)
        try:
            fcntl.ioctl(fd, TIOCSRS485, rs485)
        except (OSError, IOError) as e:
            logging.info("Serialhdl_485: TIOCSRS485 unsupported (%s); assuming auto-direction xcvr", e)

    # ---- rx path (reactor fd callback) ----
    def _handle_readable(self, eventtime):
        try:
            data = os.read(self.fd, READ_CHUNK)
        except (OSError, BlockingIOError):
            return
        if data:
            self.rx_buf += data
            self._parse(eventtime)

    def _parse(self, eventtime):
        buf = self.rx_buf
        while True:
            i = buf.find(PACK_HEAD)
            if i < 0:
                del buf[:]
                return
            if i:
                del buf[:i]                  # drop noise before the header
            if len(buf) < 3:
                return                       # need head, addr, len
            frame_len = 3 + buf[2]           # head + addr + len + (len bytes: status..crc)
            if len(buf) < frame_len:
                return                       # wait for the remainder
            frame = bytes(buf[:frame_len])
            del buf[:frame_len]
            self._dispatch(frame, eventtime)

    def _dispatch(self, frame, eventtime):
        # frame = [head, addr, len, status, func, *data, crc]
        if len(frame) >= 4 and crc8(frame[2:-1]) != frame[-1]:
            logging.warning("Serialhdl_485: bad CRC, frame=%s", frame.hex())
            # deliver anyway; flag mismatches for tuning rather than silently dropping
        addr = frame[1] if len(frame) >= 2 else None     # device address (echoed by the slave)
        func = frame[4] if len(frame) >= 5 else None      # command / function code echo
        # FIX #2 (response correlation): a waiter only accepts the frame whose (addr, cmd)
        # matches what it sent. On the shared half-duplex /dev/ttyS5 (motors 0x81-0x84,
        # CFS 0x01-0x04, steer 0x41) the old "first frame wins" path let a frame from the
        # WRONG device satisfy the wrong waiter. The binary keys on the
        # (notifications_addr, notifications_cmd) 2-tuple for exactly this reason.
        if self.pending is not None and not self.pending.test():
            want_addr, want_cmd = self.pending_match or (None, None)
            addr_ok = want_addr is None or want_addr == addr
            cmd_ok = want_cmd is None or want_cmd == func
            if addr_ok and cmd_ok:
                comp, self.pending = self.pending, None
                self.pending_match = None
                comp.complete(frame)
                return
            # Not ours: do NOT consume the waiter's completion. Fall through so a registered
            # response callback can still see it; otherwise it is dropped (correct on a
            # multi-drop bus where another device's reply must not unblock this waiter).
        for (want_addr, want_func), cb in self.response_cbs:
            if (want_addr is None or want_addr == addr) and \
               (want_func is None or want_func == func):
                try:
                    cb(frame, eventtime)
                except Exception:
                    logging.exception("serial_485: response callback error")

    # ---- tx path ----
    def _build_frame(self, data_send):
        # data_send = bytes([addr, len, status, func, *data])  (no head, no crc)
        ds = bytes(data_send)
        return bytes([PACK_HEAD]) + ds + bytes([crc8(ds[1:])])   # crc over [len,status,func,*data]

    def send(self, data_send):
        if self.fd is None:
            logging.warning("serial_485: send before connect")
            return
        try:
            os.write(self.fd, self._build_frame(data_send))
        except OSError:
            logging.exception("serial_485: write error")

    def send_with_response(self, data_send, timeout, retry):
        if self.shutdown:
            # FIX #3: do not start new bus traffic (or spin reactor.pause) once Klipper is
            # tearing the bus down.
            return None
        timeout = timeout or TIMEOUT_MAX
        tries = 3 if retry else 1
        # FIX #2: the response-match key for THIS request. data_send is
        # [addr, len, status, func, *data] (no head/crc), so the device address is byte 0 and
        # the command/func is byte 3. The slave echoes addr in frame[1] and func in frame[4];
        # _dispatch will only complete this waiter on a frame matching (addr, cmd).
        ds = bytes(data_send)
        match = (ds[0] if len(ds) >= 1 else None,
                 ds[3] if len(ds) >= 4 else None)
        # M3: half-duplex mutual exclusion via the greenlet-aware reactor.mutex(). Only one
        # transaction holds the bus at a time; a second greenlet (e.g. a steer heartbeat and
        # a CFS gcode) parks in the lock and is woken FIFO when the first releases, instead of
        # both racing past a TOCTOU bool and clobbering self.pending.
        with self.bus_lock:
            if self.shutdown:
                return None
            for n in range(tries):
                comp = self.reactor.completion()
                self.pending = comp
                self.pending_match = match
                self.send(data_send)
                res = comp.wait(self.reactor.monotonic() + timeout, None)
                self.pending = None
                self.pending_match = None
                if res is not None:
                    return res
                if self.shutdown:
                    return None
                if n + 1 < tries:
                    logging.info("serial_485: no response, retries=%d cmd=%s",
                                 n + 1, ds.hex())
            logging.info("serial_485: cmd[%s] get response or timeout", ds.hex())
            return None


class Serial_485_Wrapper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name().split()[-1]          # "serial485"
        port = config.get('serial', '/dev/ttyS5')
        baud = config.getint('baud', 230400)
        baud_const = getattr(termios, "B%d" % baud, None)
        if baud_const is None:
            raise config.error("serial_485: unsupported baud %d" % baud)
        # rts_on_send: 1 = RS485 hw mode, RTS high on send (default); 0 = RTS low on send;
        #              -1 = leave UART alone (transceiver is auto-direction)
        rts = config.getint('rts_on_send', 1, minval=-1, maxval=1)
        rts_on_send = None if rts < 0 else bool(rts)
        self.hdl = Serialhdl_485(self.printer, port, baud_const, rts_on_send)
        self.printer.register_event_handler("klippy:connect", self._connect)
        self.printer.register_event_handler("klippy:disconnect", self._disconnect)
        # FIX #3: quiesce the RS485 bus on shutdown / firmware_restart so the port stops
        # spinning reactor.pause against a tearing-down reactor and aborts any in-flight
        # request (mirrors the binary's _shutdown / _firmware_restart handlers).
        self.printer.register_event_handler("klippy:shutdown", self._shutdown)
        self.printer.register_event_handler("klippy:firmware_restart",
                                            self._firmware_restart)

    def _connect(self):
        self.hdl.connect()

    def _disconnect(self):
        self.hdl.disconnect()

    def _shutdown(self):
        # Klipper calls shutdown handlers while already shutting down: this must NEVER raise.
        try:
            self.hdl.quiesce()
        except Exception:
            logging.exception("serial_485: error during shutdown quiesce")

    def _firmware_restart(self):
        # On FIRMWARE_RESTART, abort in-flight traffic and re-arm the bus so the next
        # connect starts clean. Must not raise.
        try:
            self.hdl.quiesce()
            self.hdl.shutdown = False
        except Exception:
            logging.exception("serial_485: error during firmware_restart quiesce")

    # ---- public API (the surface used by auto_addr / motor_control / box) ----
    def cmd_send_data_with_response(self, data_send, timeout=TIMEOUT_MAX, retry=False):
        """Send [addr,len,status,func,*data] (no head/crc); return the whole response
        frame ([head..crc]) or None on timeout.

        FIX #1 (INVESTIGATED, signature intentionally PRESERVED): the confirmed binary
        contract is cmd_send_data_with_response(self, cmd, notifications, timeout), where the
        2nd positional is the (addr, cmd) response-match key. This port instead takes
        (data_send, timeout, retry). Every REAL caller binds to the port's shape, verified:
          - auto_addr_wrapper.py:434  cmd_send_data_with_response(data_send, timeout, False)
          - box.py:81                 cmd_send_data_with_response(payload, timeout)
          - motor_control_wrapper.py:279/499  cmd_send_data_with_response(payload, timeout, retry)
        None pass a separate `notifications` argument; they fold addr+cmd into byte 0/3 of
        the payload itself. Changing the signature to the binary's would BREAK all three.
        The (addr, cmd) correlation the binary's `notifications` arg provided is instead
        recovered inside send_with_response from the payload (see FIX #2). So the divergence
        from the binary is documented here, NOT reconciled, per the caller evidence."""
        return self.hdl.send_with_response(data_send, timeout, retry)

    def cmd_485_send_data(self, data_send):
        """Fire-and-forget send (no response awaited)."""
        self.hdl.send(data_send)

    def register_response(self, callback, function_code=None, address=None):
        """Register a handler for unsolicited frames, optionally filtered by function_code
        and/or device address. callback(frame, eventtime).

        Public signature is preserved: callers bind to (callback, function_code=None). The
        optional `address` kwarg is additive (default None = any address) so a handler can
        now also key on the responding device's address, matching the binary's
        (notifications_addr, notifications_cmd) correlation. NOTE: no live caller uses this
        path yet (auto_addr/box/motor_control use cmd_send_data_with_response); semantics
        beyond the (addr, func) filter remain unverified against the stock binary."""
        self.hdl.response_cbs.append(((address, function_code), callback))

    # --- periodic/background send queue (used by online-check polling) ---
    # TODO: confirm stock signature/semantics against box + online-check usage. Not required
    # for the motor handshake; safe no-op stubs for now so nothing crashes if called.
    def add_send_data(self, *args, **kwargs):
        logging.info("serial_485.add_send_data (stub): args=%s kwargs=%s", args, kwargs)

    def remove_send_data(self, *args, **kwargs):
        logging.info("serial_485.remove_send_data (stub): args=%s kwargs=%s", args, kwargs)


def load_config_prefix(config):
    return Serial_485_Wrapper(config)
