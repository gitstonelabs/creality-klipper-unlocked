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
# CHANGELOG (2026-06-20, cre-klipper-bug-hunter, SHAKEDOWN_PLAN item 4 multi-consumer):
#   M-MC1   Pending-waiter REGISTRY. The single `self.pending` slot + `self.pending_match`
#           pair is replaced by `self.pending`, a dict keyed on the (addr, cmd) 2-tuple whose
#           value is a FIFO deque of waiter records (completion + match). _dispatch routes an
#           incoming frame to the OLDEST waiter registered for that exact (addr, cmd) and
#           completes only it. This (a) keeps FIX #2's wrong-device-can't-satisfy-the-waiter
#           guarantee at the data-structure level (a frame is only ever handed to a waiter that
#           asked for that (addr, cmd)), and (b) supports MORE THAN ONE outstanding waiter
#           (box + motor_control + steer), which the single slot could not represent. Mirrors
#           the binary's `pending_notifications`/`handlers` table (cython-api.md s3) rather than
#           its single-frame model. Wildcard (addr=None / cmd=None) waiters are kept in a
#           separate bucket and matched after exact buckets, so a specific waiter always wins
#           its own reply.
#   M-MC2   Half-duplex exclusion unchanged in intent (reactor.mutex bus_lock) but now also
#           CORRECT under overlap: even if two greenlets' transactions were ever to overlap
#           (e.g. a future relaxation of the per-transaction lock, or the binary's interleaving
#           transport), the registry routes each reply to its own waiter instead of the first
#           parked completion. The lock still serializes the actual on-wire TX so a half-duplex
#           collision cannot occur on this transport.
#   M-MC3   quiesce() now fails/completes ALL registered waiters (every bucket) with None on
#           klippy:shutdown / firmware_restart, not just the one slot. No reactor pause in the
#           shutdown path; handlers still never raise.
#   Public API UNCHANGED: cmd_send_data_with_response(data_send, timeout, retry),
#   cmd_485_send_data, register_response(callback, function_code, address), add_send_data,
#   remove_send_data and the CRC-8 path are byte-for-byte the same surface. Single-consumer
#   G28 path is preserved (one waiter -> one bucket -> same complete-on-match behavior).
#   To revert: restore serial_485.py.20260620-152513.bak beside this file.
#
# CHANGELOG (2026-06-28, reader-thread RX refactor):
#   RX-THREAD  The receive path moved OFF the reactor greenlet and onto a dedicated daemon
#           reader thread. PROBLEM: the old reactor register_fd(fd, _handle_readable) RX is
#           serviced on the reactor greenlet; under reactor load the UART read landed AFTER the
#           waiter's short read window, so the servo reply was missed -> ~50-85% read success
#           even though a wire tap PROVED the bus is CRC-clean and the slave replies ~1:1. The
#           misses were RX-SERVICING LATENCY, not the wire. FIX: a plain threading.Thread
#           (daemon, default priority) does select([fd], timeout) + non-blocking os.read and
#           runs the SAME framing loop (_parse) to slice complete frames, pulling each reply
#           off the UART the instant it arrives (like the stock chelper's serialqueue reader).
#
#           THREAD-vs-REACTOR BOUNDARY (load-bearing, do not blur):
#             * Reader thread owns ONLY: self.fd (read side / os.read), self.rx_buf (byte
#               accumulator + framing -- now reader-thread-PRIVATE), self._reader_run flag,
#               and the hand-off call reactor.register_async_callback(...). It NEVER touches
#               the pending registry, completions, _tx_echo, response_cbs, bus_lock, or any
#               other reactor internal.
#             * For each fully-parsed frame the reader thread calls
#               self.reactor.register_async_callback(functools.partial(self._dispatch, frame)).
#               register_async_callback is one of the TWO thread-safe reactor entry points
#               (queue.Queue + wake-pipe). It later runs callback(eventtime) EXACTLY ONCE on
#               the REACTOR thread; the partial expands to self._dispatch(frame, eventtime),
#               matching the existing _dispatch(self, frame, eventtime) signature.
#             * THEREFORE the entire waiter/registry/completion/_tx_echo path stays on the
#               reactor greenlet, single-threaded, UNTOUCHED -- no lock added to pending.
#               _dispatch, _deliver_to_waiter, _register/_unregister_waiter, send(),
#               send_with_response(), bus_lock and the echo guard are byte-for-byte unchanged.
#
#           LIFECYCLE: the reader thread lives connect()..disconnect(), NOT across quiesce.
#             * connect(): open + config the fd, THEN start the reader thread.
#             * disconnect(): set the stop flag, join() with a bounded timeout (the loop's only
#               blocking call is select() with a finite timeout, so it wakes and observes the
#               flag within one timeout period -> no hang), THEN os.close the fd. fd close is
#               LAST so no os.read is in flight when the fd number is freed (avoids EBADF /
#               fd-reuse). If the bounded join still finds the thread alive, close the fd as a
#               forcing function and join again.
#             * quiesce() (klippy:shutdown / firmware_restart): does NOT stop the reader thread
#               and does NOT close the fd -- the bus is re-armed (shutdown=False), reusing the
#               SAME fd and SAME reader thread WITHOUT a reopen, exactly as the old code reused
#               the fd. The reader tolerates shutdown=True (frames still arrive, but no waiters
#               -> _deliver returns False -> response_cbs fan-out or drop, which is fine).
#           Public API and all return types UNCHANGED.
#
# CHANGELOG (2026-07-03, RX-loss fix, logic-analyzer-backed):
#   RX-RESYNC  The 2026-07-02/03 LA sessions (captures/la-openstack-20260702 +
#           la-stock-07-03-2026-1250am) PROVED the servos answer on the wire (cut-cal 0x11 03
#           arm echoed in ~170-200us on the OPEN build; stock sweep 104/104) while this host
#           logged recv:None -- the loss is in THIS parser. Two defects fixed in _parse:
#           (1) LEN SANITY: a corrupted len byte (clipped TX echo) made the parser wait for up
#               to 258 phantom bytes, accumulating the real reply + following frames into one
#               mega-frame that was then discarded -- the boot-sweep ~98%-loss cascade. buf[2]
#               outside [3, MAX_FRAME_DATA=0x30] now rejects the header and resyncs at once.
#           (2) RESYNC-INSIDE: a CRC-failed parse used to discard the WHOLE frame_len window
#               (del buf[:frame_len]) -- a sheared echo swallowed the servo reply's 0xF7
#               invisibly. Now only the header byte is consumed (del buf[:1]) and the window is
#               re-scanned, so the reply parses on the next pass.
#           Every reader-side discard is now COUNTED (_rx_crc_drops/_rx_len_rejects) and logged
#           (first 200 verbatim, then every 50th) so a wire capture matches klippy.log 1:1;
#           counters surfaced via get_status (Moonraker "serial_485 serial485" object).
#
# CHANGELOG (2026-07-03 NIGHT, collision-verdict build):
#   RX-NOISE  Added _rx_noise_bytes: bytes the header hunt skips (garbage with no leading
#           0xF7) plus the rare MAX_RXBUF trim. The LA proved the sweep loss is a PHYSICAL
#           bus collision (two devices answering 0x81; replies mutilated on the wire), and
#           most mutilated replies reach this reader as headerless byte salad -- invisible
#           to the crc/len counters (427 wire bursts vs ~200 counted drops in boot-11).
#           Counter-only (no per-byte log), exposed via get_status. Accounting model: total
#           reader loss = noise-bytes + len-rejects + crc-drops (events; each event's
#           discarded span belongs to the event, not to noise).
#           NO parser recovery was added for merged/collided bytes ON PURPOSE: the bytes are
#           destroyed at the physical layer (framing errors at the tap); there is nothing to
#           recover host-side. See the capture folder's ANALYSIS_20260703_collision_verdict.md.
#
# SPDX-License-Identifier: GPL-3.0-or-later
# gitStoneLabs

import logging, os, termios, fcntl, struct, collections, itertools
import threading, functools, select, errno, time

PACK_HEAD   = 0xF7
CRC_POLY    = 0x07
TIMEOUT_MAX = 1.0
READ_CHUNK  = 4096           # one syscall drains a back-to-back frame burst off the tty
SELECT_TIMEOUT = 0.5         # reader-loop wait period; backstop wake (self-pipe is primary)
MAX_RXBUF   = 65536          # cap the reader's accumulator so line noise can't grow unbounded
MAX_INFLIGHT = 256           # cap in-flight async _dispatch callbacks queued to the reactor
MAX_EOF_RUN = 5              # consecutive zero-byte reads tolerated before declaring a real EOF
MAX_FRAME_DATA = 0x30        # largest plausible len byte (biggest observed wire frame: 0x22 material
                             # map); a bigger value in buf[2] is noise/corruption, never a real frame

# Linux RS485 ioctl (drivers/tty): put the UART in hardware RS485 mode (RTS = DE).
TIOCSRS485               = 0x542F
SER_RS485_ENABLED        = (1 << 0)
SER_RS485_RTS_ON_SEND    = (1 << 1)
SER_RS485_RTS_AFTER_SEND = (1 << 2)

# Modem-line ioctls (set bits / clear bits) -- used to park RTS+DTR to the same static level
# the stock .so leaves on /dev/ttyS5 (read live as TIOCMGET=0x6). The transceiver is
# auto-direction (proven 2026-06-27), so this is line-state parity, not direction control.
TIOCMBIS                 = 0x5416
TIOCM_DTR                = 0x002
TIOCM_RTS                = 0x004


def crc8(data):
    # CRC-8, poly 0x07, init 0x00, MSB-first, no reflection, no final xor.
    # Pure function over a byte buffer: no shared state, thread-safe. Called from
    # _build_frame (TX, reactor thread) AND _dispatch (RX, reactor thread). After the
    # reader-thread refactor _dispatch still runs on the reactor, so crc8 stays reactor-side;
    # it is nonetheless safe on either thread because it touches nothing shared.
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
    # Low-level half-duplex RS485 framing over a tty. The RECEIVE path runs on a dedicated
    # daemon reader thread (os.read + frame slicing); each complete frame is marshalled to the
    # Klipper reactor greenlet via reactor.register_async_callback so all waiter/completion
    # logic stays single-threaded on the reactor. The TRANSMIT path (send/send_with_response)
    # and every waiter/registry/completion operation run on the reactor greenlet, unchanged.
    def __init__(self, printer, port, baud_const, rts_on_send):
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.port = port
        self.baud_const = baud_const
        self.rts_on_send = rts_on_send          # True / False / None(skip)
        self.fd = None
        # --- reader-thread control (RX-THREAD refactor) ---
        # self._reader     : the daemon Thread (None when not running) -- also the
        #                    "is-running" sentinel so disconnect() stays idempotent.
        # self._reader_run : threading.Event; set == "keep looping", cleared == "stop".
        #                    The reader re-checks it every SELECT_TIMEOUT so a clean stop
        #                    never depends on bytes arriving.
        # self._reader_done: set by the reader in its finally so disconnect()/health checks
        #                    can confirm the thread is truly gone.
        self._reader = None
        self._reader_run = threading.Event()
        self._reader_done = threading.Event()
        # Self-pipe wake: _stop_reader writes one byte to _wake_w; the reader selects on _wake_r
        # alongside the tty fd and exits via the run-flag check WITHOUT the tty fd ever being
        # closed underneath an in-flight select/os.read. This removes the fd-reuse TOCTOU that a
        # forced os.close(fd)-to-wake would create (see _stop_reader). Created in connect(),
        # closed in disconnect() AFTER the reader has joined.
        self._wake_r = None
        self._wake_w = None
        # _reader_epoch: bumped each _start_reader. Captured into each _dispatch partial so a
        # frame queued by an OLD reader (still draining the reactor async queue after a
        # disconnect/reconnect) is dropped instead of acting on a torn-down/re-armed registry.
        self._reader_epoch = 0
        # _inflight: number of _dispatch callbacks the reader has queued to the reactor that have
        # not yet run. Reader increments under _inflight_lock before register_async_callback and
        # drops the frame if it would exceed MAX_INFLIGHT (a babbling/flooding device can't grow
        # the reactor's async queue without bound); _dispatch decrements on the reactor thread.
        self._inflight = 0
        self._inflight_lock = threading.Lock()
        # rx_buf is now READER-THREAD-PRIVATE: only _bg_thread/_parse accumulate and slice it.
        # Created and owned by the reader thread (allocated at the top of _bg_thread), never
        # rebound by the reactor, so the "reader-thread-private" invariant is literally true.
        self.rx_buf = bytearray()
        # M-MC1: pending-waiter REGISTRY keyed on the (addr, cmd) 2-tuple. value = FIFO deque of
        # waiter records {id, comp, match}. Supports MORE THAN ONE outstanding waiter (box +
        # motor_control + steer) and guarantees a frame is only ever handed to a waiter that
        # asked for that exact (addr, cmd). Mirrors the binary's pending_notifications/handlers
        # table (cython-api.md s3) instead of the old single-slot model. A waiter whose match
        # has a None addr or None cmd (wildcard) is stored under the (None, None) bucket and is
        # only consulted after the exact-(addr,cmd) bucket, so a specific waiter wins its reply.
        # REACTOR-OWNED: written/read only by _register/_unregister/_deliver/quiesce, all of
        # which run on the reactor greenlet. The reader thread NEVER touches it (it only enqueues
        # a register_async_callback), so no lock is required.
        self.pending = {}                       # {(addr|None, cmd|None): deque([waiter, ...])}
        self._waiter_seq = itertools.count(1)   # monotonically-increasing waiter id (debug/FIFO)
        self.response_cbs = []                  # [((addr or None, func or None), callback)]
        # M3: half-duplex mutual exclusion. Replaced the old `bus_busy` TOCTOU spin-bool with
        # Klipper's greenlet-aware reactor.mutex(): a real FIFO lock that yields the greenlet
        # while waiting instead of a check-then-set bool two greenlets could both pass.
        # Purely internal to this handler; no public API change. GREENLET-aware (NOT a
        # threading.Lock): reactor-side only, never acquired from the reader thread.
        self.bus_lock = self.reactor.mutex()
        self.shutdown = False                   # set by Serial_485_Wrapper._shutdown (quiesce)
        # Half-duplex echo guard: the exact frame last written, so _dispatch can drop the Hi's
        # own transmission heard back on the 2-wire bus instead of completing the waiter with it.
        # None when no echo is outstanding. See send() / _dispatch(). REACTOR-OWNED: written in
        # send() and read+cleared in _dispatch(), both on the reactor greenlet -- the reader
        # thread never reads _tx_echo (echo-compare stays inside _dispatch), so it is race-free.
        #
        # COUNT-BASED echo guard (RX-THREAD fix): the async hand-off decouples the echo _dispatch
        # from the send() that set _tx_echo, so on the identical-frame retry path a STALE queued
        # echo from attempt 1 can run AFTER attempt 2's send() re-armed the guard with the same
        # bytes. A single-shot guard would let that stale echo disarm attempt 2's live guard, and
        # attempt 2's own echo would then be mis-delivered to its waiter as the reply. We instead
        # COUNT how many identical echoes are owed: each send() of frame==_tx_echo bumps
        # _tx_echo_owed; _dispatch drops one owed echo per match. N stale echoes drop N echoes,
        # never one drop + one mis-delivery. Both fields are reactor-only -> still no lock.
        self._tx_echo = None
        self._tx_echo_owed = 0
        # RX-LOSS INSTRUMENTATION (2026-07-03, LA-capture-backed): the 2026-07-02/03 logic-analyzer
        # sessions proved the servos ANSWER on the wire (cut-cal arm echoed in ~170-200us; stock
        # sweep 100%) while this host logged recv:None -- the loss is in THIS rx path. These
        # counters make every reader-side discard visible so a wire capture and klippy.log can be
        # matched 1:1. READER-THREAD-OWNED writers (single writer); the reactor/get_status only
        # reads them (benign int reads, no lock needed).
        self._rx_crc_drops = 0        # frames discarded by the reader CRC pre-filter
        self._rx_len_rejects = 0      # implausible len byte (buf[2] > MAX_FRAME_DATA or < 3)
        self._rx_drop_logged = 0      # how many discards have been logged (log-flood cap)
        self._rx_drop_last_log = 0.0  # wall-clock throttle for the steady-state log tail
        # NOISE-BYTES counter (2026-07-03 NIGHT): bytes discarded OUTSIDE any recognized
        # frame (pre-header garbage the find-0xF7 scan skips, plus the rare MAX_RXBUF trim).
        # The collision-mutilated servo replies mostly arrive as byte salad with no leading
        # 0xF7, so they were invisible to the crc/len counters -- the LA showed 427 garbled
        # bursts in the boot-11 sweep while the host counted ~200 drops. ACCOUNTING MODEL
        # (reviewer MED-2): total reader-side loss = rx_noise_bytes (headerless garbage)
        # + rx_len_rejects + rx_crc_drops (0xF7-led fragments, counted as EVENTS whose
        # discarded spans are attributed to the event, not to noise). Wire orphan BYTES
        # therefore reconcile against noise-bytes plus the per-event spans, not against any
        # single counter. Reader-thread-owned like the others.
        self._rx_noise_bytes = 0      # bytes skipped hunting for the next 0xF7 (+ overflow trim)

    def rx_stats(self):
        return {'rx_crc_drops': self._rx_crc_drops,
                'rx_len_rejects': self._rx_len_rejects,
                'rx_noise_bytes': self._rx_noise_bytes}

    @staticmethod
    def _resync(buf):
        # READER THREAD. Discard a rejected header and jump straight to the NEXT 0xF7 in ONE
        # slice (reviewer F1: per-byte del buf[:1] was O(n) memmove per resync byte -> O(n^2)
        # inside a garbage flood near MAX_RXBUF). Identical semantics: everything before the
        # next candidate header is unparseable by definition (it contains no 0xF7).
        nxt = buf.find(PACK_HEAD, 1)
        if nxt < 0:
            del buf[:]
        else:
            del buf[:nxt]

    def _log_rx_drop(self, kind, frame_bytes):
        # READER THREAD. Loud enough to diagnose (every drop early on), capped so a babbling
        # device cannot flood klippy.log: first 200 drops verbatim, then every 50th, and
        # (reviewer F2) never more than ~1 line/s in the steady-state tail.
        self._rx_drop_logged += 1
        total = self._rx_crc_drops + self._rx_len_rejects
        if self._rx_drop_logged > 200:
            now = time.monotonic()
            if (self._rx_drop_logged % 50) != 0 or now - self._rx_drop_last_log < 1.0:
                return
            self._rx_drop_last_log = now
        logging.warning("serial_485: RX %s-drop #%d (crc=%d len=%d) bytes=%s",
                        kind, total, self._rx_crc_drops, self._rx_len_rejects,
                        bytes(frame_bytes).hex())

    # ---- lifecycle ----
    def connect(self):
        # DOUBLE-CONNECT GUARD: if connect() ever re-fires without an intervening disconnect()
        # (klippy:connect re-fire / a reconnect path), tearing down the prior fd + reader first
        # prevents leaking the old daemon thread and the old fd (an orphaned reader still reading
        # an unowned fd integer). disconnect() is idempotent, so this is safe when nothing is open.
        if self.fd is not None or (self._reader is not None and self._reader.is_alive()):
            logging.error("Serialhdl_485: connect() with transport already open; "
                          "tearing down prior fd/reader first")
            self.disconnect()
        logging.info("Serialhdl_485: opening %s (rts_on_send=%s)", self.port, self.rts_on_send)
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._config_tty(fd)
        self._config_rs485(fd)
        self._park_modem_lines(fd)
        # Self-pipe for clean reader wake-on-stop (no closing the data fd under select/read).
        self._wake_r, self._wake_w = os.pipe()
        os.set_blocking(self._wake_r, False)
        self.fd = fd
        # RX-THREAD: replace reactor.register_fd(fd, _handle_readable) with a dedicated daemon
        # reader thread. Start it AFTER the fd is open + fully configured. The thread owns the
        # os.read + framing; each complete frame is marshalled back to the reactor for dispatch.
        self._start_reader()

    def disconnect(self):
        # Reactor thread. ORDERING IS LOAD-BEARING: stop + join the reader thread BEFORE closing
        # the fd, so no os.read is ever in flight on a fd number we are about to free (closing
        # first races the reader -> EBADF or, worse, reading a reused fd). Idempotent: a second
        # call (self._reader already None) is a no-op for the thread half.
        self._stop_reader()
        # Close the tty fd LAST (reader is joined-gone, so no os.read/select is in flight on it).
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        # Close the self-pipe AFTER the reader is gone (it selected on _wake_r).
        for attr in ("_wake_r", "_wake_w"):
            wfd = getattr(self, attr)
            if wfd is not None:
                try:
                    os.close(wfd)
                except OSError:
                    pass
                setattr(self, attr, None)

    def _start_reader(self):
        # Reactor thread. Arm the run flag and spawn the daemon reader. daemon=True is a
        # last-resort backstop (a wedged reader can never block interpreter exit); it is NOT
        # the stop mechanism -- the run flag + self-pipe wake are.
        #
        # Precondition: no live reader (connect()'s double-connect guard joins any prior one).
        # Fail loud rather than silently leak a thread if that precondition is ever violated.
        if self._reader is not None and self._reader.is_alive():
            logging.error("Serialhdl_485: _start_reader with a reader already alive; refusing")
            return
        # rx_buf is allocated by the reader thread itself (top of _bg_thread) so it is owned
        # entirely by the reader for its lifetime -- the reactor never rebinds it.
        self._reader_epoch += 1
        with self._inflight_lock:
            self._inflight = 0
        self._reader_run.set()
        self._reader_done.clear()
        self._reader = threading.Thread(
            target=self._bg_thread, args=(self.fd, self._wake_r, self._reader_epoch),
            name="rs485-reader", daemon=True)
        self._reader.start()

    def _stop_reader(self):
        # Reactor thread (disconnect). Ask the loop to exit, wake it via the self-pipe (NOT by
        # closing the tty fd out from under select/os.read -- that opened an fd-reuse TOCTOU on
        # the force path), then join. The reader selects on [fd, _wake_r]; a one-byte write to
        # _wake_w makes select return immediately, the reader sees the cleared run flag and
        # exits. SELECT_TIMEOUT is now only a backstop, not the primary wake. Idempotent: a
        # second call (self._reader already None) returns at once.
        #
        # Crucially the tty fd is NEVER closed here -- disconnect() closes it only AFTER this
        # returns and the reader has joined-gone, so no os.read/select is ever in flight on a fd
        # number about to be freed (no EBADF, no fd-reuse onto another subsystem's descriptor).
        t = self._reader
        if t is None:
            return
        self._reader_run.clear()
        # Wake the reader immediately via the self-pipe (best effort).
        if self._wake_w is not None:
            try:
                os.write(self._wake_w, b"x")
            except OSError:
                pass
        # _reader_done is the authoritative "reader has run its finally and is exiting" signal;
        # join is the authoritative "thread object is gone". Wait on the Event first (bounded),
        # then join to reap. The self-pipe makes this return in microseconds on the happy path.
        self._reader_done.wait(timeout=SELECT_TIMEOUT * 4)
        t.join(timeout=SELECT_TIMEOUT * 4)
        if t.is_alive():
            # Wedged reader (should be unreachable: the self-pipe wakes select unconditionally and
            # the run flag is clear). We do NOT close the tty fd to force it -- closing a fd a
            # live thread may be blocked on is the exact fd-reuse hazard we removed. daemon=True
            # is the backstop: a stuck reader can never block interpreter exit. Leave it and log.
            logging.error("Serialhdl_485: reader did not exit after self-pipe wake; "
                          "leaving daemon thread (NOT force-closing fd to avoid fd-reuse)")
        self._reader = None

    def quiesce(self):
        # FIX #3 / M-MC3: stop the bus cleanly on klippy:shutdown / firmware_restart. Sets the
        # shutdown flag so send_with_response refuses to start new traffic or spin
        # reactor.pause, and wakes EVERY greenlet parked in comp.wait (across all (addr, cmd)
        # buckets) by completing its completion with None, so each returns rather than hanging
        # on the dead bus. Called from within a shutting-down reactor: must not raise.
        #
        # RX-THREAD INVARIANT: quiesce does NOT stop the reader thread and does NOT close the
        # fd. The bus is re-armed (firmware_restart sets shutdown=False) reusing the SAME fd and
        # SAME reader thread WITHOUT a reopen -- matching the old code, which also left the fd
        # registered across quiesce. The reader thread's lifetime is bound to connect..disconnect
        # only. The reader tolerates shutdown=True: frames still arrive but no waiters exist, so
        # _deliver_to_waiter returns False and they fall to response_cbs / are dropped.
        self.shutdown = True
        # Disarm any outstanding echo guard so a re-arm (firmware_restart) doesn't carry a stale
        # owed-echo count that could swallow a legitimate post-restart frame.
        self._tx_echo = None
        self._tx_echo_owed = 0
        buckets, self.pending = self.pending, {}
        for waiters in buckets.values():
            for w in waiters:
                comp = w["comp"]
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

    def _park_modem_lines(self, fd):
        # Assert RTS+DTR to match the static state the stock .so leaves on /dev/ttyS5
        # (TIOCMGET read live as 0x6: RTS=1, DTR=1, rock-stable across 125k samples taken
        # DURING reads -> auto-direction transceiver, RTS is an idle park, NOT a per-TX DE
        # toggle). Line-state parity with stock; never gates direction. Skipped when the
        # hardware-RS485 path above already owns RTS (rts_on_send is not None).
        if self.rts_on_send is not None:
            return
        try:
            fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_RTS | TIOCM_DTR))
        except (OSError, IOError) as e:
            logging.info("Serialhdl_485: modem-line park (TIOCMBIS) failed (%s)", e)

    # ---- rx path (DEDICATED READER THREAD) ----
    def _bg_thread(self, fd, wake_r, epoch):
        # Runs on the READER THREAD. fd / wake_r / epoch are passed in (snapshotted at start) so
        # the reader never reads a reactor-side rebind. Touches ONLY: the captured fd (read side),
        # self._reader_run, self.rx_buf (private accumulator it ALLOCATES here), the framing in
        # _parse, the _inflight counter (under its lock), and the thread-safe
        # reactor.register_async_callback hand-off. It NEVER touches the pending registry,
        # completions, _tx_echo, response_cbs, or bus_lock.
        #
        # Wait primitive is select([fd, wake_r], timeout): the self-pipe wake_r makes a clean stop
        # return in microseconds (no dependency on tty bytes arriving and no closing the tty fd
        # under the syscall); SELECT_TIMEOUT is only a backstop tick. The outer try/except makes
        # any parser bug LOUD; the finally signals _reader_done and, if this was NOT a commanded
        # stop, marshals a transport-fault to the reactor so a self-exit doesn't leave a silently
        # dead bus that parks every future send for its full timeout.
        self.rx_buf = bytearray()            # reader-OWNED for the whole thread lifetime
        eof_run = 0
        clean_stop = False
        try:
            while self._reader_run.is_set():
                try:
                    rlist, _, _ = select.select([fd, wake_r], [], [], SELECT_TIMEOUT)
                except (OSError, ValueError):
                    # fd closed under us (ValueError: negative/closed fd) or EBADF from select.
                    break
                if wake_r in rlist:
                    # Stop signal: drain the pipe and let the run-flag check end the loop.
                    try:
                        os.read(wake_r, 64)
                    except OSError:
                        pass
                    if not self._reader_run.is_set():
                        clean_stop = True
                        break
                if fd not in rlist:
                    continue                 # timeout tick / wake-only -> re-check run flag, loop
                try:
                    data = os.read(fd, READ_CHUNK)
                except OSError as e:
                    if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EINTR):
                        continue             # spurious readable / signal -> retry
                    if e.errno == errno.EBADF:
                        break                # fd was closed -> exit
                    logging.exception("serial_485: reader os.read failed")
                    break
                if not data:
                    # Zero-byte read. PARITY: the old reactor _handle_readable returned on this
                    # and was re-invoked on the next readable event, so a TRANSIENT zero-read
                    # self-recovered. A bare break would permanently kill RX on a momentary tty
                    # glitch -> dark bus until a physical power-cycle (this Hi can't soft-restart).
                    # So tolerate a short run of zero-reads and only declare a real EOF after
                    # MAX_EOF_RUN consecutive ones. select keeps returning fd readable on a true
                    # hangup, so this bounds the spin while still self-healing a blip.
                    eof_run += 1
                    if eof_run >= MAX_EOF_RUN:
                        logging.warning("serial_485: reader got persistent EOF on %s; exiting",
                                        self.port)
                        break
                    continue
                eof_run = 0
                # Accumulate + frame on the reader thread. _parse hands each COMPLETE frame to
                # the reactor (it does NOT dispatch here).
                self.rx_buf += data
                self._parse(epoch)
        except Exception:
            # Last-resort net: a parser bug must not vanish silently and leave a dead bus.
            logging.exception("serial_485: reader thread crashed")
        finally:
            self._reader_done.set()
            # If the loop ended for any reason OTHER than a commanded stop (EOF, EBADF, select
            # error, parser crash) while the run flag was still set, the RX path is now dead for
            # the rest of the session. Surface it to the reactor thread-safely instead of dying
            # quietly: _on_reader_died sets shutdown + drains parked waiters so send_with_response
            # returns None immediately rather than parking every call for its full timeout x retry.
            if not clean_stop and self._reader_run.is_set():
                try:
                    self.reactor.register_async_callback(self._on_reader_died)
                except Exception:
                    logging.exception("serial_485: failed to marshal reader-died fault")

    def _on_reader_died(self, eventtime):
        # REACTOR THREAD (via register_async_callback). The reader self-exited unexpectedly
        # (transport fault, not a commanded disconnect). Mark the bus down so send_with_response
        # stops parking every call, wake every parked waiter with None, and log loudly. We do NOT
        # call printer.invoke_shutdown(): a soft shutdown on this Hi trips the key298 MCU crash,
        # so a noisy-but-alive klippy is safer than forcing the exact teardown that bricks it.
        # The human sees the error and can power-cycle deliberately.
        logging.error("serial_485: RX reader thread exited unexpectedly; "
                      "RS485 bus is DOWN (sends will return None). Power-cycle to recover.")
        self.shutdown = True
        buckets, self.pending = self.pending, {}
        for waiters in buckets.values():
            for w in waiters:
                comp = w["comp"]
                if comp is not None and not comp.test():
                    try:
                        comp.complete(None)
                    except Exception:
                        logging.exception("serial_485: error aborting pending on reader death")

    def _parse(self, epoch):
        # READER THREAD. Frame-extraction loop over self.rx_buf (reader-thread-private): find
        # 0xF7, need head+addr+len (3 bytes), frame_len = 3 + buf[2], wait for the remainder,
        # slice a fully-owned `bytes` frame (NOT a view aliasing rx_buf), and marshal it to the
        # reactor via reactor.register_async_callback(functools.partial(self._dispatch, frame,
        # epoch)) so _dispatch runs ONCE on the reactor thread.
        #
        # TWO reader-side filters protect the reactor's async queue from an unbounded flood
        # (a babbling/chattering device, or the boot motor_init bad-CRC burst):
        #   (1) CRC pre-check HERE (crc8 is a documented pure function, safe on either thread):
        #       drop bad-CRC frames before the hand-off so the dominant flood source (the bad-CRC
        #       burst) never reaches the reactor queue at all. The echo guard MUST stay on the
        #       reactor (it touches _tx_echo), so a good-CRC echo still rides through to _dispatch.
        #   (2) an in-flight cap (_inflight vs MAX_INFLIGHT): even a stream of well-formed frames
        #       cannot grow the reactor's queue+wake-pipe without bound; excess frames are dropped
        #       with a rate-limited warning. _dispatch decrements _inflight on the reactor thread.
        buf = self.rx_buf
        while True:
            i = buf.find(PACK_HEAD)
            if i < 0:
                self._rx_noise_bytes += len(buf)   # all garbage, no header candidate
                del buf[:]
                break
            if i:
                self._rx_noise_bytes += i
                del buf[:i]                  # drop noise before the header
            if len(buf) < 3:
                break                        # need head, addr, len
            # LEN SANITY (2026-07-03 RX-loss fix, LA-backed): a corrupted len byte (e.g. a clipped
            # TX echo with a flipped bit) used to make the parser wait for up to 258 phantom bytes,
            # accumulating the REAL reply (and subsequent frames) into one doomed mega-frame that
            # was then silently discarded -- the ~98% sweep-loss cascade. No legit frame's len byte
            # exceeds MAX_FRAME_DATA (biggest observed wire frame data-len is 0x22) or is below 3
            # ([status, func] + crc). Reject the header and RESYNC from the very next byte.
            if buf[2] < 3 or buf[2] > MAX_FRAME_DATA:
                self._rx_len_rejects += 1
                self._log_rx_drop("len", buf[:min(len(buf), 8)])
                self._resync(buf)
                continue
            frame_len = 3 + buf[2]           # head + addr + len + (len bytes: status..crc)
            if len(buf) < frame_len:
                break                        # wait for the remainder
            frame = bytes(buf[:frame_len])   # fully-owned, does not alias the live rx_buf
            # (1) Reader-side CRC pre-filter, now WITH resync-inside + accounting (2026-07-03).
            # Identical check to _dispatch's bad-CRC guard (crc8 over frame[2:-1] vs frame[-1]).
            # On failure we consume ONLY the header byte and re-scan INSIDE the failed window:
            # a sheared/corrupted TX echo can no longer swallow the servo reply that follows it
            # (the reply's own 0xF7 is found on the next pass and parses cleanly). Good-CRC echoes
            # still pass to _dispatch (the echo guard is reactor-side). Every discard is counted
            # and logged (capped) so a wire capture can be matched drop-for-drop.
            if len(frame) >= 4 and crc8(frame[2:-1]) != frame[-1]:
                self._rx_crc_drops += 1
                self._log_rx_drop("crc", frame)
                self._resync(buf)
                continue
            del buf[:frame_len]
            # (2) In-flight backpressure: bound the number of _dispatch callbacks queued to the
            # reactor. Increment under the lock; if over the cap, DROP the frame (a since-dead or
            # babbling device can't grow the reactor queue without bound) and rate-limit the log.
            with self._inflight_lock:
                if self._inflight >= MAX_INFLIGHT:
                    over = True
                else:
                    self._inflight += 1
                    over = False
            if over:
                if (self._inflight & 0x3F) == 0:
                    logging.warning("serial_485: in-flight cap (%d) hit, dropping frames",
                                    MAX_INFLIGHT)
                continue
            # Thread-safe hand-off: register_async_callback queues + wakes the reactor pipe and
            # runs callback(eventtime) exactly once on the reactor thread. The partial expands to
            # self._dispatch(frame, epoch, eventtime), matching _dispatch(self, frame, epoch,
            # eventtime). epoch lets _dispatch drop frames queued by a since-superseded reader.
            self.reactor.register_async_callback(
                functools.partial(self._dispatch, frame, epoch))
        # Cap the accumulator so a stream of garbage (a lost framing byte / line noise) can't
        # grow memory without bound; keep only a trailing window to re-sync on the next 0xF7.
        if len(buf) > MAX_RXBUF:
            logging.warning("serial_485: rxbuf overflow (%d), resyncing", len(buf))
            self._rx_noise_bytes += len(buf) - 256   # MED-2: the trim is accounted too
            del buf[:-256]

    def _dispatch(self, frame, epoch, eventtime):
        # REACTOR THREAD (invoked via register_async_callback). All three guards (echo /
        # bad-CRC / correlation) stay here so _tx_echo, the pending registry and the completions
        # remain single-threaded on the reactor. frame = [head, addr, len, status, func, *data, crc]
        #
        # In-flight accounting: this frame was counted into _inflight by the reader before it was
        # queued; decrement it now (under the lock) on EVERY return path. Done first so an early
        # return below can't leak the counter.
        with self._inflight_lock:
            if self._inflight > 0:
                self._inflight -= 1
        # EPOCH guard: drop a frame queued by a reader that has since been superseded (a
        # disconnect/reconnect bumped _reader_epoch). Such a stale callback would otherwise act on
        # a torn-down / re-armed registry. On the normal path epoch == self._reader_epoch.
        if epoch != self._reader_epoch:
            return
        # Half-duplex echo guard (COUNT-BASED): the Hi hears its own TX back FIRST. _tx_echo holds
        # the last frame written and _tx_echo_owed how many identical copies are still owed an
        # echo-drop (the identical-frame retry path can owe more than one). Drop one owed echo per
        # match. This swallows a STALE queued echo from a prior attempt without disarming the live
        # send's guard, so attempt 2's real reply is never mis-completed with its own echo bytes.
        if self._tx_echo is not None and frame == self._tx_echo and self._tx_echo_owed > 0:
            self._tx_echo_owed -= 1
            if self._tx_echo_owed == 0:
                self._tx_echo = None
            return
        if len(frame) >= 4 and crc8(frame[2:-1]) != frame[-1]:
            # Bad CRC = a line-turnaround glitch or a clipped echo, NOT a real reply: the wire tap
            # proved good replies are ALWAYS CRC-valid. Drop it -- never hand corrupted bytes to a
            # waiter. (Delivering bad-CRC frames "anyway" was the open path's 25%+bad-CRC symptom.)
            logging.warning("Serialhdl_485: bad CRC dropped, frame=%s", frame.hex())
            return
        addr = frame[1] if len(frame) >= 2 else None     # device address (echoed by the slave)
        func = frame[4] if len(frame) >= 5 else None      # command / function code echo
        # FIX #2 / M-MC1 (response correlation): a waiter only accepts the frame whose
        # (addr, cmd) matches what it sent. On the shared half-duplex /dev/ttyS5 (motors
        # 0x81-0x84, CFS 0x01-0x04, steer 0x41) the old "first frame wins" path let a frame
        # from the WRONG device satisfy the wrong waiter. The binary keys on the
        # (notifications_addr, notifications_cmd) 2-tuple for exactly this reason. The registry
        # holds a FIFO deque of waiters per (addr, cmd), so the OLDEST waiter for this exact
        # (addr, cmd) gets this reply; a wildcard waiter (None addr/cmd) is only consulted if
        # no exact waiter is registered, so a specific waiter always wins its own reply.
        if self._deliver_to_waiter(frame, addr, func):
            return
        # Not ours (no matching waiter): fall through so a registered response callback can
        # still see it; otherwise it is dropped (correct on a multi-drop bus where another
        # device's reply must not unblock an unrelated waiter).
        for (want_addr, want_func), cb in self.response_cbs:
            if (want_addr is None or want_addr == addr) and \
               (want_func is None or want_func == func):
                try:
                    cb(frame, eventtime)
                except Exception:
                    logging.exception("serial_485: response callback error")

    # ---- pending-waiter registry (M-MC1) ---- [REACTOR THREAD ONLY]
    def _register_waiter(self, comp, match):
        # match = (addr|None, cmd|None). Append a waiter record to its (addr, cmd) bucket's
        # FIFO deque so multiple outstanding waiters (box + motor_control + steer) coexist and
        # are served oldest-first. Returns the record so the caller can deregister it exactly.
        waiter = {"id": next(self._waiter_seq), "comp": comp, "match": match}
        self.pending.setdefault(match, collections.deque()).append(waiter)
        return waiter

    def _unregister_waiter(self, waiter):
        # Idempotent removal (the waiter may already have been consumed by _deliver_to_waiter
        # or drained by quiesce). Drops the bucket once empty so the dict does not grow.
        bucket = self.pending.get(waiter["match"])
        if bucket is None:
            return
        try:
            bucket.remove(waiter)
        except ValueError:
            pass
        if not bucket:
            self.pending.pop(waiter["match"], None)

    def _deliver_to_waiter(self, frame, addr, func):
        # Route an incoming frame to the OLDEST live waiter that asked for this exact
        # (addr, cmd); fall back to a wildcard waiter only if no exact one is registered, so a
        # specific waiter always wins its own reply. Returns True if a waiter was completed.
        for key in ((addr, func), (addr, None), (None, func), (None, None)):
            bucket = self.pending.get(key)
            if not bucket:
                continue
            while bucket:
                waiter = bucket.popleft()
                comp = waiter["comp"]
                if comp is not None and not comp.test():
                    if not bucket:
                        self.pending.pop(key, None)
                    comp.complete(frame)
                    return True
                # comp already completed/aborted (e.g. timed out): skip it and try the next.
            self.pending.pop(key, None)
        return False

    # ---- tx path ---- [REACTOR THREAD]
    def _build_frame(self, data_send):
        # data_send = bytes([addr, len, status, func, *data])  (no head, no crc)
        ds = bytes(data_send)
        return bytes([PACK_HEAD]) + ds + bytes([crc8(ds[1:])])   # crc over [len,status,func,*data]

    def send(self, data_send):
        if self.fd is None:
            logging.warning("serial_485: send before connect")
            return
        frame = self._build_frame(data_send)
        # Half-duplex 2-wire bus + auto-direction transceiver: the UART hears its OWN frame back
        # (echo) before the slave replies. The echo carries the same (addr, func) as the request,
        # i.e. the waiter's exact match key, so without a guard _dispatch would complete the
        # waiter with the echo (the request's data) instead of the slave's reply. Record the
        # exact bytes so _dispatch can drop the echo once. (2026-06-27 wire tap: the bus is 100%
        # CRC-clean -- the corruption was always the echo, never the wire.)
        #
        # RX-THREAD NOTE: _tx_echo is set here on the reactor thread and read+cleared in
        # _dispatch, which ALSO runs on the reactor thread (via register_async_callback). The
        # reader thread never reads _tx_echo, so this assignment is race-free. The echo frame is
        # parsed off the wire by the reader thread, marshalled to the reactor, and the
        # echo-compare happens on the reactor -- no cross-thread write/read on _tx_echo.
        #
        # COUNT-BASED arming: if we are re-sending the byte-IDENTICAL frame (the retry path), we
        # are now owed ONE MORE echo-drop rather than overwriting the single slot -- otherwise a
        # stale queued echo from the previous attempt could disarm this attempt's guard and let
        # its own echo be mis-delivered as the reply. A different frame resets the owed count to 1.
        if self._tx_echo == frame:
            self._tx_echo_owed += 1
        else:
            self._tx_echo = frame
            self._tx_echo_owed = 1
        try:
            os.write(self.fd, frame)
            # Half-duplex turnaround (2026-06-29): block until the UART has FULLY shifted out the
            # frame so the auto-direction transceiver releases the line BEFORE the slave answers.
            # os.write returns while the TX FIFO is still draining (line still driven); a wire tap
            # proved Y (0x82, the RMA'd servo) receives the request on the bus but stays silent --
            # it senses a busy line and never replies -- while it answers stock's chelper (which
            # drains TX) 100%. tcdrain costs ~300us for a 7-byte frame at 230400, on the reactor
            # thread; the reader thread (separate fd consumer) is unaffected.
            termios.tcdrain(self.fd)
        except OSError:
            logging.exception("serial_485: write error")

    def send_with_response(self, data_send, timeout, retry):
        if self.shutdown:
            # FIX #3: do not start new bus traffic (or spin reactor.pause) once Klipper is
            # tearing the bus down.
            return None
        timeout = timeout or TIMEOUT_MAX
        # 2026-06-28: 5 attempts (4 retries) when retry is set, to match the stock .so's send
        # budget. The stock capture shows the FOC servo missing the first attempt on the MAJORITY
        # of motor frames and the reply landing on the 2nd-4th try (its "retries = 4..0" countdown);
        # the prior tries=3 under-retried exactly the frames the wire shows needing the full budget.
        # Mirrors [motor_control] retries: 4 in motor_control.cfg. A no-reply broadcast passes
        # retry=False -> tries=1, so a wake/poke is still single-shot.
        tries = 5 if retry else 1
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
        # both racing past a TOCTOU bool. M-MC1: each attempt registers its completion in the
        # (addr, cmd) registry and deregisters it (idempotently) once the wait returns, so a
        # late reply cannot satisfy a since-timed-out waiter and an unrelated device's reply
        # cannot unblock this one.
        #
        # RX-THREAD: comp.wait() parks THIS greenlet until the reader thread parses the reply,
        # marshals it to the reactor, and _dispatch -> _deliver_to_waiter -> comp.complete runs
        # on the reactor. The reply is now pulled off the UART the instant it lands (no longer
        # waiting for the reactor to service a registered fd), which is the whole point of the
        # refactor.
        with self.bus_lock:
            if self.shutdown:
                return None
            for n in range(tries):
                comp = self.reactor.completion()
                waiter = self._register_waiter(comp, match)
                self.send(data_send)
                res = comp.wait(self.reactor.monotonic() + timeout, None)
                self._unregister_waiter(waiter)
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
        # connect starts clean. Must not raise. RX-THREAD: quiesce leaves the reader thread and
        # the fd alive, so re-arming (shutdown=False) resumes on the SAME live reader without a
        # reopen -- the reader was never stopped.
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

    def get_status(self, eventtime):
        # RX-loss instrumentation (2026-07-03): surfaces the reader-side discard counters via
        # Moonraker (printer objects -> "serial_485 serial485") so a bench session can read them
        # without grepping klippy.log. Plain int reads of reader-thread-owned counters: race-free
        # enough for telemetry.
        return self.hdl.rx_stats()


def load_config_prefix(config):
    return Serial_485_Wrapper(config)
