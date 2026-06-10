# Creality Hi protocol reference

This is the consolidated wire and data-format reference for the modules in `extras/`. It
covers four things the stack depends on:

1. the `0xF7` RS485 frame and its CRC-8 (used by every RS485 module),
2. the CFS filament function codes,
3. the FOC motor parameter model on the same `0xF7` bus,
4. the prtouch_v3 firmware sample-buffer compression.

Every claim below carries a source tag. `[capture]` means it was read off a live byte capture
and CRC-verified. `[binary]` means it came from reverse-engineering a Creality `.cpython-39.so`
or a plain-Python file Creality left on the board. `[inferred]` means it is reasoned from
adjacent evidence and is not yet on the wire. Values without a tag are derived from a tagged
fact in the same row.

The evidence behind this document, the protocol decode, the ELF and Cython review of the `.cpython-39.so` modules, and the paired RS485 and firmware captures dated 2026-06-02 to 2026-06-04, is the project's internal reverse-engineering record.

---

## 1. The `0xF7` RS485 frame

One frame format and one CRC cover the entire bus: CFS filament boxes, the X/Y FOC servos,
the addressing layer, and broadcasts. The CFS module, the motor module, and `serial_485.py`
all build and parse this exact frame.

### 1.1 Physical layer

| Property | Value | Source |
|---|---|---|
| Port (stock Hi) | `/dev/ttyS5` | [binary] auto_addr_wrapper.py, serial_485.py |
| Baud | 230400 | [capture] motor handshake decodes clean at 230400 |
| Framing | 8N1, raw (no parity, 1 stop) | [binary] serial_485.py `_config_tty` (CS8, no PARENB, no CSTOPB) |
| Duplex | half-duplex, multi-drop | [binary] single mainboard transceiver shared by all devices |
| Direction control | UART hardware RS485 mode, RTS drives DE/RE (`TIOCSRS485`) | [binary] serial_485.py `_config_rs485`; `rts_on_send: -1` skips it for an auto-direction transceiver |
| Transceiver (motor bus) | 3PEAK 8-pin (U31) | [binary] hardware notes |

On a non-Creality host the same bus runs over a USB-RS485 adapter; the adapter handles
direction automatically, so set `rts_on_send: -1`.

### 1.2 Frame layout

On the wire:

```
[0xF7][addr][len][status][func][ data... ][crc8]
```

| Offset | Size | Field | Encoding | Notes |
|---|---|---|---|---|
| 0 | 1 | `head` | `0xF7` | `PACK_HEAD`, the sync byte. [capture] |
| 1 | 1 | `addr` | u8 | slave address (see §1.3). [capture] |
| 2 | 1 | `len` | u8 | `len(data) + 3`. Counts status + func + data + crc. Excludes head and addr. [binary] auto_addr_wrapper.py, serial_485.py |
| 3 | 1 | `status` | u8 | `0x00` = OK on requests and normal responses; non-zero = error. [capture] |
| 4 | 1 | `func` | u8 | function code (see §2, §3). [capture] |
| 5 | `len-3` | `data` | bytes | payload, function-specific. [capture] |
| last | 1 | `crc8` | u8 | CRC over `[len, status, func, *data]` (see §1.4). [capture] |

Total frame length on the wire is `3 + len`. The parser finds `0xF7`, reads `len` at offset 2,
then waits for `3 + len` bytes before dispatching (`serial_485.py` `_parse`).

Caller and transport contract: higher layers build `[addr, len, status, func, *data]` (no head,
no crc). The transport prepends `0xF7` and appends the CRC on send, and returns the whole
received frame including head and crc. [binary] serial_485.py `_build_frame`,
`cmd_send_data_with_response`.

### 1.3 Addresses

| addr | device | Source |
|---|---|---|
| `0x01`-`0x04` | CFS filament boxes 1-4 | [capture] CFS toolchange capture |
| `0x81` | X-axis FOC servo motor | [capture] motor X handshake |
| `0x82` | Y-axis FOC servo motor | [capture] motor handshake; `[binary]` motor_control strings |
| `0x83`, `0x84` | further closed-loop motors | [binary] auto_addr_wrapper.py address range |
| `0x85` | per-toolhead motor (UniID-enumerated, firmware `mot2_023_...`) | [capture] appeared inside the CFS toolchange capture |
| `0x91`, `0x92` | belt-tension motors | [binary] auto_addr_wrapper.py |
| `0xFF` | broadcast, all devices | [capture] CFS loader-to-app frame |
| `0xFE` | broadcast, motor/box group (MB) | [capture] CFS get-slave-info frame |
| `0xFD` | broadcast, CLM group | [binary] auto_addr_wrapper.py |
| `0xFC` | broadcast, BTM group | [binary] auto_addr_wrapper.py |

Note on enumeration: device discovery uses the addressing function codes (`0xA0`/`0xA1`/`0xA3`,
§2), not a motor-specific opcode. The motor `func 0x0E` is "read motor address," not "enumerate."
[capture] motor handshake.

### 1.4 CRC-8 (verified)

| Parameter | Value |
|---|---|
| Width | 8 bits |
| Polynomial | `0x07` |
| Init | `0x00` |
| Reflect in / out | none |
| Final XOR | none |
| Bit order | MSB-first |
| Covered bytes | `frame[2:-1]` = `[len, status, func, *data]` (excludes head, addr, and the crc byte itself) |

Reference implementation (this is the `crc8` in `serial_485.py` and the `crc8_cfs` in
`creality_cfs.py`):

```python
def crc8(data):
    # CRC-8, poly 0x07, init 0x00, MSB-first, no reflection, no final xor.
    crc = 0
    for b in data:
        crc ^= (b & 0xFF)
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc
```

Verification: this CRC was confirmed over 16 real frames spanning both device classes (7 motor,
9 CFS), each computed over `frame[2:-1]` and matched against the frame's last byte. All 16
passed. The same routine was run elsewhere over 331/331 frames in
`buffer_test_20260520_022430.bin` and 5324/5324 frames in
`cfs_toolchange_capture_20260520_013844.bin` with zero mismatches. [capture]

Test vector (motor read-address response, the canonical one):

```
frame:  f7 81 04 00 0e 81 00
crc8([0x04, 0x00, 0x0e, 0x81]) = 0x00   (matches the trailing byte)
```

Two more, to cover a payload-bearing frame and a CFS frame:

```
f7 81 07 00 06 33 33 33 3f ec   crc8([07,00,06,33,33,33,3f]) = 0xec   (motor READ -> float 0.7)
f70106ff100200007e              crc8([06,ff,10,02,00,00])    = 0x7e   (CFS extrude)
```

### 1.5 Per-function timeouts

The transport keys the response timeout off the function code, not a single global value.
Observed motor waits are roughly 6 to 50 ms. The CFS module uses 1.0 s for the discovery
broadcast (`CMD_GET_SLAVE_INFO`), 0.05 s for addressing commands, and 0.1 s for operational
commands. [binary] creality_cfs.py `CMD_TIMEOUTS`; motor `.so` `cmd_timeout` table.

---

## 2. CFS filament function codes

The CFS module (`creality_cfs.py`) and the addressing layer share the `0xF7` frame above. The
addressing function codes (`0xA0`-`0xA3`, `0x0B`) are also used by the box and motor enumeration
paths, so they are listed once here.

Direction is host-to-device for requests; responses come back on the same address.

### 2.1 Addressing layer

| func | name | direction | request data | response | Source |
|---|---|---|---|---|---|
| `0xA0` | `CMD_SET_SLAVE_ADDR` | host -> dev | UniID + assigned address | echo | [example] `f7011100a0010100112233445566778899aabb44` (synthetic device ID) |
| `0xA1` | `CMD_GET_SLAVE_INFO` | host -> bcast `0xFE` | `[fe fe]` | per-box UniID frames | [capture] `f7fe0500a1fefef8` |
| `0xA2` | `CMD_ONLINE_CHECK` | host -> dev | none | liveness | [capture] `f7010300a2da` |
| `0xA3` | `CMD_GET_ADDR_TABLE` | host -> dev | none | address table | [capture] `f7010300a3dd` |
| `0x0B` | `CMD_LOADER_TO_APP` | host -> bcast `0xFF` | `[00]` | none | [capture] `f7ff04000b00cf` |

### 2.2 Box operations (confirmed on the wire)

| func | name | direction | request data | response | Source |
|---|---|---|---|---|---|
| `0x04` | `CMD_SET_BOX_MODE` | host -> box | mode byte | ack | [capture] `f70105ff04000190` |
| `0x08` | `CMD_GET_BOX_STATE` | host -> box | none | state byte | [capture] `f70104ff0800db` |
| `0x0D` | `CMD_SET_PRE_LOADING` | host -> box | slot mask | ack | [capture] `f70105ff0d0f0169` |
| `0x10` | `CMD_EXTRUDE_PROCESS` | host -> box | slot + length | ack | [capture] `f70106ff100200007e` |
| `0x11` | `CMD_RETRUDE_PROCESS` | host -> box | slot + length | ack | [capture] `f70105ff110201d8` |
| `0x14` | `CMD_GET_VERSION_SN` | host -> box | none | 22-byte version/SN ASCII | [capture] `f701190014313133313430305a...` |
| `0xF0` | `CMD_VERSION_INFO` | dev -> host | n/a | ASCII version, e.g. `cfs0_050_G32-cfs0_000_113` | [capture] `f7011c00f0636673305f...` |

### 2.3 Box operations surface-mined but not yet on the wire

These appear as `MOTOR_*`/CFS strings in the `.so` but their function bytes have not been
captured. They are placeholders in `creality_cfs.py` (the `CMD_*_TODO` constants) and need a
targeted CFS capture to assign codes. [binary] / [inferred]

`create_connect` (likely `0x01`), `communication_test`, `get_buffer_state`,
`get_filament_sensor_state`, `get_hardware_status`, `get_rfid`, `get_remain_len`,
`measuring_wheel`, `ctrl_connection_motor_action`, `extrude2_process`, `tighten_up_enable`.

---

## 3. The FOC motor parameter model (`0xF7` bus, addr `0x81`/`0x82`)

The X/Y closed-loop servos sit on the same `0xF7` bus. `motor_init` is pure RS485 configuration;
it causes no motion (motion is STEP/DIR through Klipper's stepper path). The motor function codes
below were decoded from a live X-servo `motor_init` handshake that Creality shipped with full
per-frame logging on, cross-checked against the plain-Python `auto_addr_wrapper.py` transport and
the `motor_control_wrapper.so` strings. [capture] + [binary]

### 3.1 Motor function codes

| func | meaning | direction | request data | response data | Source |
|---|---|---|---|---|---|
| `0x0E` | read motor address | host -> dev | `[02]` | `[addr]`, e.g. `0x81` | [capture] |
| `0x0F` | read version (`MOTOR_VERSION`) | host -> dev | `[00]` | 12-byte version struct | [capture] |
| `0x11` | stall-homing mode (`MOTOR_STALL_MODE`) | host -> dev | `[mode]`: 01=enter, 02=exit, 03=clear | `[mode]` echo | [capture] |
| `0x0C` | read block (also `MOTOR_CHECK_PROTECTION_AFTER_HOME`) | host -> dev | `[block_id]`: `0x0B`=protection, `0x05`=id | 8 bytes (all-zero protection block = no fault) | [capture] |
| `0x06` | FOC parameter engine (read/write/apply) | host -> dev | sub-command byte first (§3.2) | value, width from response len (§3.2) | [capture] |

The encoder/electrical calibration and flash-to-NVM functions
(`MOTOR_ENCODER_CALIBRATE_OFFICIAL`, `MOTOR_FLASH_PARAM`, the `MOTOR_ELEC_OFFSET_CALIBRATE`
family) exist as `.so` strings but were not captured because they move or persist; their frame
formats are [inferred] and out of scope here. [binary]

### 3.2 `func 0x06` sub-commands

The first data byte after `func 0x06` is the sub-command.

| sub | op | request | response | Source |
|---|---|---|---|---|
| `0x02` | READ param | `[02, idx]` (len=5) | `[value...]`, width per response len | [capture] |
| `0x01` | WRITE param | `[01, idx, value...]` (len=7 or 9) | `[value...]` (device echoes what it stored) | [capture] |
| `0x03` | APPLY/commit | `[03]` (len=4) | `[0x01]` = OK | [capture] |

Value width is read from the response `len`:

| response len | value width | encoding | Source |
|---|---|---|---|
| 7 | 4 bytes | float32 little-endian, IEEE-754 | [capture] |
| 5 | 2 bytes | int16 little-endian | [capture] |
| 4 | 1 byte | u8 | [capture] |

Most FOC gains are float32. A subset are int16 flags or counts. The int16 indices observed are
`0x0c 0x42 0x43 0x5e 0x6e 0x7a 0x80 0xad 0xc8 0xcc 0xd9`. [capture]

### 3.3 `motor_init` sequence (observed, in order)

1. `0x0E [02]` -> read address (confirm the servo is present and its address).
2. `0x0C [0x0B]` then `0x0C [0x05]` -> read two ID/info blocks (8 bytes each; all-zero on the
   captured unit).
3. Parameter sweep: for each managed index, `0x06` READ the current value; for the subset the
   host wants to change, `0x06` WRITE the desired value (device echoes it).
4. `0x06` APPLY (sub `03`) -> commit.

[capture] motor X handshake.

### 3.4 Parameter index map

The firmware uses a fixed per-parameter index that is axis-agnostic; the config just prefixes
`x_` or `y_`. A 52-parameter index-to-name map was recovered by ordered pairing of
`motor_control.cfg`'s `x_<name>: <value>` lines against the capture's read sweep, with every
value cross-checked. The 8 rows where the read value differed from the cfg value are exactly the
parameters `motor_control` overwrites during init, which mutually confirms the map and the
write-set. The full table is in the project's decoded motor-protocol notes. [capture]

Subsystems covered by the map: stall and calibration parameters, motor R/L/Ke, three cascaded
PID loops (position then speed then current, each with FAL nonlinear gains), the LESO observer,
FWC field-weakening, a current notch filter, protection limits, `subdivision` (microsteps), and
`zazen` (standstill hold mode). [capture]

A note for the open driver: the `.so` `.rodata` carries 171 unique FOC system-parameter name
strings, of which 52 are exercised by the captured `motor_init` and are the mapped, validated
set. The other ~119 are calibration, driver-board, and diagnostic parameters that the boot-time
init does not touch. Treat only the 52 as confirmed. [binary] motor_control_wrapper.elf-map.md
/ [capture] for the 52.

### 3.5 Behaviour with a silent motor

On the reference repaired printer the Y servo is electrically dead (the 3PEAK RS485 chip on the
S42C failed). Observed live: klippy reached ready and ran `motor_init`; X (`0x81`) enumerated and
swept fully; Y (`0x82`) received two frames that timed out; klippy did not crash. The historic
"key798" crash ("Motor connection failed, exceeding maximum retry count") is tied to
`MOTOR_CHECK_PROTECTION_AFTER_HOME`, which runs at homing time, not at boot. The open driver must
tolerate a silent motor during the sweep and make the post-home protection check a no-op for an
absent motor. X homes on its physical `!PC7` endstop, not a closed-loop stall. [capture]

---

## 4. prtouch_v3 firmware sample-buffer compression

prtouch_v3 is the strain-gauge nozzle probe. It does not use the `0xF7` RS485 bus. It talks to
the probe MCU over Klipper's own host-to-MCU serial command channel; the relevant commands are
listed in §4.3. What this section documents is the compression format the firmware uses for the
sample buffers it returns. [binary] prtouch_v3_wrapper.elf-map.md §4a

### 4.1 Compressed buffer format

A returned buffer (ticks or datas) is:

```
count (1 byte) + 2-bit-per-value width bitmap (ceil(2n/8) bytes, big-endian) + values
```

| Field | Encoding | Notes |
|---|---|---|
| `count` | u8 | number of values `n` in the buffer |
| width bitmap | `ceil(2n/8)` bytes, big-endian bit order | 2 bits per value; value `k` width = `((bitmap >> 2k) & 3) + 1` bytes |
| values | variable | each value signed little-endian, width from the bitmap |

Value 0 is absolute. Values 1 and after are cumulative signed deltas: each is added to the
running sum to reconstruct the absolute sample. The same scheme applies to both ticks and datas
(ticks reconstruct as a monotonic time axis with a 4-byte first value and 3-byte deltas;
pressure datas use a 3-byte first value with 1- or 2-byte deltas). [binary] / [capture]

### 4.2 Verification

The offline validation harness decodes the paired raw capture and compares against the
ground-truth `PRES_DATA_CH0_SRC_WAVE`. Result: "DATAS: 64 samples, match ground truth = True;
TICKS: 64 samples, monotonic = True." The decoder implementation is `_unzip_buf` in the port
(it corresponds to the binary's `unzip_data`, wrapper VA `0x11031c`). [capture]

Open piece: the binary's `unzip_data(self, data, signed)` takes a `signed` flag. The tick stream
is unsigned and the pressure stream is signed, so the flag must be honored; hardcoding
`signed=True` corrupts the tick stream. [binary] prtouch_v3_wrapper.cython-api.md.

### 4.3 prtouch MCU command channel (context, not `0xF7`)

These are the Klipper-mcu serial command format strings between the host module and the probe
MCU. `%c`=u8, `%u`=u32, `%i`=i32, `%s`=string, `%.*s`=length-prefixed blob. The two `resault_*`
commands carry the compressed buffers from §4.1 in their `ticks=%.*s datas=%.*s` fields.
[binary] prtouch_v3_wrapper.elf-map.md §4a

```
start_prtouch_pres   oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u
                     min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u
start_prtouch_step   oid=%c aqc_tick=%u
start_prtouch_apax   oid=%c cfg_regs=%c acq_tick=%u
read_prtouch_pres    oid=%c is_src=%c ch=%c idx=%c len=%c
read_prtouch_step    oid=%c idx=%c len=%c
resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s
resault_prtouch_step oid=%c buf_len=%c idx=%c len=%c ticks=%.*s datas=%.*s
ack_prtouch          oid=%c err=%c expar0=%u expar1=%u
```

`is_src=1` selects the SRC (unfiltered) wave; `is_src=0` selects the filtered wave. `cfg_regs` is
the ADC config byte; the module supports both CS1237 and HX711 front ends (`pres_use_hx711`
switches them), and the exact `cfg_regs` register meaning is the one piece that needs either a
live capture or the MCU firmware to pin fully. [binary] / [inferred]

---

## 5. Byte-by-byte examples

### 5.1 Motor read-address exchange (the canonical pairing)

```
host -> X:   81 04 00 0e 02
             addr=0x81  len=0x04  status=0x00  func=0x0e(read addr)  data=[0x02]
             on wire after transport:  f7 81 04 00 0e 02 <crc>

X -> host:   f7 81 04 00 0e 81 00
             head=0xf7 addr=0x81 len=0x04 status=0x00 func=0x0e data=[0x81] crc=0x00
             crc8([04,00,0e,81]) = 0x00  -> the address is 0x81
```

### 5.2 Motor FOC parameter READ (float32)

```
host -> X:   81 05 00 06 02 0d
             func=0x06 sub=0x02(READ) idx=0x0d

X -> host:   f7 81 07 00 06 33 33 33 3f ec
             len=0x07 -> 4-byte value -> float32 LE [33 33 33 3f] = 0.7
             crc8([07,00,06,33,33,33,3f]) = 0xec
             (idx 0x0d = param_stall_cur_A)
```

### 5.3 Motor FOC parameter WRITE (float32) and APPLY

```
host -> X:   81 09 00 06 01 46 00 00 c8 42
             func=0x06 sub=0x01(WRITE) idx=0x46 value=float32 LE [00 00 c8 42] = 100.0

X -> host:   f7 81 07 00 06 00 00 c8 42 d4
             device echoes the stored value 100.0   crc=0xd4

host -> X:   81 04 00 06 03
             func=0x06 sub=0x03(APPLY)

X -> host:   f7 81 04 00 06 01 21
             data=[0x01] = OK   crc=0x21
             (idx 0x46 = controller_pos_loop_pid_param_kp)
```

### 5.4 CFS extrude

```
host -> box: f7 01 06 ff 10 02 00 00 7e
             addr=0x01 len=0x06 status=0xff func=0x10(EXTRUDE_PROCESS) data=[02 00 00]
             crc8([06,ff,10,02,00,00]) = 0x7e
```

Note: CFS operational frames use `status=0xff` in the request, not `0x00`. The CRC still covers
`[len, status, func, *data]` unchanged. [capture]

### 5.5 CFS discovery broadcast

```
host -> bcast: f7 fe 05 00 a1 fe fe f8
               addr=0xfe(MB bcast) len=0x05 status=0x00 func=0xa1(GET_SLAVE_INFO) data=[fe fe]
               crc8([05,00,a1,fe,fe]) = 0xf8
```

---

## 6. Open questions and targeted captures

| # | Gap | What would close it | Source |
|---|---|---|---|
| 1 | No standalone passive-tap `.bin` of an isolated `/dev/ttyS5` motor bus. Motor frames are log-derived (request and response byte-exact) plus the `0x85` motor that appeared inside the CFS capture. | A clean FTDI passive tap on `/dev/ttyS5` during a full `motor_init`. Raises the motor decode from log-derived to verified-on-hardware. | §3 |
| 2 | Homing-path motor frames not captured. `MOTOR_STALL_MODE` (`0x11`) and the protection-after-home `0x0C [0x0B]` framing appear only during `G28`; only the cutter-cal path exercised the stall mode. | A gated `G28` with the motor tap running, on a printer where homing is safe. | §3.1 |
| 3 | `func 0x06` encoder/electrical-calibration and flash-to-NVM frames unknown. | Capture during `MOTOR_ENCODER_CALIBRATE_OFFICIAL` / `MOTOR_FLASH_PARAM` (moves or persists, so supervised only). | §3.1 |
| 4 | ~11 CFS box ops surface-mined from `.so` strings but their function bytes are not on the wire. | A CFS load capture exercising connect, buffer-state, RFID, measuring-wheel, and the tighten-up path. | §2.3 |
| 5 | prtouch `cfg_regs` ADC config byte semantics (CS1237 vs HX711 register meaning). | A live prtouch capture, or the probe MCU firmware. | §4.3 |
| 6 | prtouch live read-back timing and the chunked-read arg order (`read_prtouch_pres` idx/len sequencing) are not yet exercised end-to-end. | A supervised on-printer probe cycle; the buffer decode itself is already byte-verified offline. | §4 |

---

## 7. Confirmation sources at a glance

| What | Confirmed by | Where |
|---|---|---|
| `0xF7` frame + CRC-8 poly `0x07` | live captures, 5655 capture frames + 16 verified test frames across both classes | [capture] |
| CFS function codes `0x04`/`0x08`/`0x0D`/`0x10`/`0x11`/`0x14`/`0xF0` + addressing `0xA0`-`0xA3`/`0x0B` | CFS toolchange capture | [capture] |
| Motor function codes `0x06`/`0x0C`/`0x0E`/`0x0F`/`0x11` | live X-servo `motor_init` log (request + response byte-exact) | [capture] |
| 52-param FOC index map | ordered pairing of `motor_control.cfg` against the read sweep | [capture] |
| 171 FOC param-name vocabulary, transport tunneling, method tables | `motor_control_wrapper.so` ELF + Cython reverse | [binary] |
| prtouch buffer compression + MCU command strings | `prtouch_v3_wrapper.so` ELF reverse + `final_verify.py` against ground-truth wave | [binary] + [capture] |
```
