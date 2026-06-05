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
        self.response_cbs = []                  # [(func_code or None, callback)]
        self.bus_busy = False                   # half-duplex guard (see send_with_response)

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
        if self.pending is not None and not self.pending.test():
            comp, self.pending = self.pending, None
            comp.complete(frame)
            return
        func = frame[4] if len(frame) >= 5 else None
        for want_func, cb in self.response_cbs:
            if want_func is None or want_func == func:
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
        timeout = timeout or TIMEOUT_MAX
        tries = 3 if retry else 1
        # Half-duplex bus: only one transaction in flight. Callers come from the (serial)
        # gcode/ready flow, so a soft guard is enough; pause-yield if one is already running.
        guard_deadline = self.reactor.monotonic() + 5.0
        while self.bus_busy and self.reactor.monotonic() < guard_deadline:
            self.reactor.pause(self.reactor.monotonic() + 0.001)
        self.bus_busy = True
        try:
            for n in range(tries):
                comp = self.reactor.completion()
                self.pending = comp
                self.send(data_send)
                res = comp.wait(self.reactor.monotonic() + timeout, None)
                if res is not None:
                    self.pending = None
                    return res
                self.pending = None
                if n + 1 < tries:
                    logging.info("serial_485: no response, retries=%d cmd=%s",
                                 n + 1, bytes(data_send).hex())
            logging.info("serial_485: cmd[%s] get response or timeout", bytes(data_send).hex())
            return None
        finally:
            self.bus_busy = False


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

    def _connect(self):
        self.hdl.connect()

    def _disconnect(self):
        self.hdl.disconnect()

    # ---- public API (the surface used by auto_addr / motor_control / box) ----
    def cmd_send_data_with_response(self, data_send, timeout=TIMEOUT_MAX, retry=False):
        """Send [addr,len,status,func,*data] (no head/crc); return the whole response
        frame ([head..crc]) or None on timeout."""
        return self.hdl.send_with_response(data_send, timeout, retry)

    def cmd_485_send_data(self, data_send):
        """Fire-and-forget send (no response awaited)."""
        self.hdl.send(data_send)

    def register_response(self, callback, function_code=None):
        """Register a handler for unsolicited frames (optionally filtered by function_code).
        callback(frame, eventtime). NOTE: exact stock semantics unverified."""
        self.hdl.response_cbs.append((function_code, callback))

    # --- periodic/background send queue (used by online-check polling) ---
    # TODO: confirm stock signature/semantics against box + online-check usage. Not required
    # for the motor handshake; safe no-op stubs for now so nothing crashes if called.
    def add_send_data(self, *args, **kwargs):
        logging.info("serial_485.add_send_data (stub): args=%s kwargs=%s", args, kwargs)

    def remove_send_data(self, *args, **kwargs):
        logging.info("serial_485.remove_send_data (stub): args=%s kwargs=%s", args, kwargs)


def load_config_prefix(config):
    return Serial_485_Wrapper(config)
