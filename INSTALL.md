# Installing creality-klipper-unlocked

This repo is the full set of Creality Hi Klipper extra modules, with the
proprietary `.cpython-39.so` wrappers rewritten as open GPL-3.0 Python. The
modules load by their Klipper `[section]` names, the same names the stock
firmware uses, so they are drop-in on a stock Creality Hi and they also run on
mainline Klipper on a Jetson, a Pi, or a third-party mainboard over a USB-RS485
adapter.

There are two install paths:

- Stock Creality Hi: replace the locked `.so` wrappers with these `.py` files.
- Non-Creality / mainline Klipper: copy the same `.py` files into `klippy/extras/`
  and point the RS485 transport at a USB-RS485 adapter.

The modules in `extras/`:

| File | Loads as section | Replaces |
|---|---|---|
| `io_remap.py` | `[io_remap]` | already-open Creality GPL helper (never a `.so`) |
| `prtouch_v3.py` | `[prtouch_v3]` | `prtouch_v3_wrapper.cpython-39.so` |
| `serial_485.py` | `[serial_485 serial485]` | `serial_485_wrapper.cpython-39.so` |
| `auto_addr.py` | `[auto_addr]` | `auto_addr_wrapper.py` (open on device) |
| `filament_rack.py` | `[filament_rack]` | `filament_rack_wrapper.cpython-39.so` |
| `box.py` | `[box]` | `box_wrapper.cpython-39.so` |
| `motor_control.py` | `[motor_control]` | `motor_control_wrapper.cpython-39.so` |
| `steer.py` | `[steer]` | already open (Creality shipped `steer_wrapper.py`) |
| `external_material.py` | `[external_material]` | `external_material_wrapper.py` (open on device) |
| `creality_cfs.py` | `[creality_cfs]` | standalone CFS driver (its own serial port) |

`prtouch_v3.py` is finalized in a separate pass and added last, so it may not be
present in `extras/` yet. If it is absent, omit the `[prtouch_v3]` section and
keep the stock binary until the file lands.

A reference config holding only these sections, with the real F018 pin values,
is at `config/printer-hi.cfg.example`.

## Port ownership: serial_485 vs creality_cfs

`serial_485` and `creality_cfs` must not own the same serial port at the same
time. They are two different transports:

- `serial_485.py` opens the RS485 bus directly (`[serial_485 serial485]`,
  `serial: /dev/ttyS5`) and every other RS485 module on the Hi (`box`, `steer`,
  `external_material`, `auto_addr`, `motor_control`) rides on it via
  `bus: serial485`. This is the stack the Hi uses.
- `creality_cfs.py` is the standalone CFS driver. It opens its OWN serial port
  with pyserial (`[creality_cfs] serial_port: ...`). It is the path for a host
  that has a USB-RS485 adapter dedicated to the CFS and is NOT running the
  shared `serial_485` transport.

On one host, pick one owner per physical port. If `[serial_485 serial485]` has
`serial: /dev/ttyS5`, do not also give `[creality_cfs]` `serial_port: /dev/ttyS5`.
Two openers on one tty produce read collisions and CRC errors. On the Hi, use the
`serial_485` + `box` path. On a non-Creality host with a single CFS on a USB
dongle and nothing else on that bus, the standalone `creality_cfs` path is
simpler.

## Path A: stock Creality Hi (F018)

The stock firmware loads its locked wrappers from
`/usr/share/klipper/klippy/extras/`. Replace them with the open `.py` files.

### 1. Back up the stock wrappers

Do not delete them. Rename so you can revert.

```sh
cd /usr/share/klipper/klippy/extras/
for m in serial_485_wrapper box_wrapper motor_control_wrapper \
         steer_wrapper filament_rack_wrapper prtouch_v3_wrapper \
         external_material_wrapper auto_addr_wrapper; do
    [ -f "$m.cpython-39.so" ] && mv "$m.cpython-39.so" "$m.cpython-39.so.ORIG"
done
```

The stock loader shims (for example `serial_485.py` doing
`from .serial_485_wrapper import Serial_485_Wrapper`) are replaced by the open
modules of the same `[section]` name, so copy the open files in next.

### 2. Copy the open modules in

```sh
cp extras/*.py /usr/share/klipper/klippy/extras/
```

Files copied: `io_remap.py`, `serial_485.py`, `auto_addr.py`, `filament_rack.py`,
`box.py`, `motor_control.py`, `steer.py`, `external_material.py`,
`creality_cfs.py`, and `prtouch_v3.py` once it lands. `creality_cfs.py` is the
bundled copy of the standalone driver; it only activates if you add a
`[creality_cfs]` section, which the Hi does not use (the Hi uses `[box]` on the
shared transport).

### 3. Keep your config sections

The stock F018 already declares these sections across `printer.cfg`, `box.cfg`,
and `motor_control.cfg`:

- `printer.cfg`: `[io_remap]`, `[prtouch_v3]`, `[steer]`
- `box.cfg`: `[serial_485 serial485]`, `[auto_addr]`, `[filament_rack]`, `[box]`
- `motor_control.cfg`: `[motor_control]`

The open modules read the same keys, so the existing config loads unchanged. The
exact sections, with the real pin values, are in
`config/printer-hi.cfg.example`. Confirm `[serial_485 serial485]` has
`serial: /dev/ttyS5` and `baud: 230400`, and that `[box]` has `bus: serial485`
so the box rides the shared transport rather than opening its own port.

### 4. Y-axis note for the repaired printer

On the Hi whose Y closed-loop servo lost its RS485 transceiver, Y now runs as a
BTT S42C in plain STEP/DIR mode on `[stepper_y]`. The open `motor_control.py`
tolerates the silent Y: it logs and skips the absent motor, registers no
closed-loop stall endstop on Y, and makes the post-home protection check a no-op
for the missing motor, so the printer boots and homes. X stays a managed
closed-loop servo at address 0x81. No config change is required beyond leaving
`[motor_control]` as in `config/printer-hi.cfg.example`. The Y FOC parameter
block is retained for documentation and is not pushed to the dead servo. The
S42C wiring is in the hardware notes on the bus, not in this file.

### 5. Restart Klipper and check the log

```sh
systemctl restart klipper
```

Watch `klippy.log` for each module loading its section without a
"failed to load" or "unknown command" line. A successful boot reaches "Printer
is ready" with the RS485 bus open.

### Reverting

Restore the renamed wrappers and remove the open copies:

```sh
cd /usr/share/klipper/klippy/extras/
for m in serial_485_wrapper box_wrapper motor_control_wrapper \
         steer_wrapper filament_rack_wrapper prtouch_v3_wrapper \
         external_material_wrapper auto_addr_wrapper; do
    [ -f "$m.cpython-39.so.ORIG" ] && mv "$m.cpython-39.so.ORIG" "$m.cpython-39.so"
done
systemctl restart klipper
```

## Path B: non-Creality / mainline Klipper

The same modules run on mainline Klipper on a non-Creality host (a Jetson, a Pi,
or a third-party mainboard such as a BTT or Octopus). The difference is the RS485
bus is reached over a USB-RS485 adapter instead of the Hi's `/dev/ttyS5`, and the
host has no nozzle_mcu / bed_mcu split, so prtouch and io_remap pins that point
at `nozzle_mcu:` do not apply.

### 1. Copy the modules

```sh
cp extras/*.py ~/klipper/klippy/extras/
```

### 2. Pick the transport

For the full RS485 stack (boxes, steer, external material, auto-addressing,
closed-loop motors), use `serial_485` and have the other modules ride it:

```ini
[serial_485 serial485]
serial: /dev/serial/by-id/usb-1a86_USB_Single_Serial_XXXX-if00
baud: 230400

[box]
bus: serial485
# ... box geometry keys; copy from config/printer-hi.cfg.example and adjust
```

Find the stable adapter path with `ls /dev/serial/by-id/`. Prefer a `by-id` path
over `/dev/ttyUSB0`, which can move when other USB devices are plugged in.

For a single CFS box and nothing else on the bus, the standalone driver is
simpler and owns its own port:

```ini
[creality_cfs]
serial_port: /dev/serial/by-id/usb-1a86_USB_Single_Serial_XXXX-if00
baud: 230400
box_count: 1
```

Use one or the other on a given port, not both (see the ownership rule above).

### 3. RS485 adapter wiring

A CH341 or FTDI USB-RS485 adapter carries A, B, and GND only. The CFS connector
also has a +24 V pin that must come from the printer or a 24 V supply, never from
the USB adapter. The CFS bus runs at 230400 8N1. For a cable run over roughly
2 metres, or a chain of boxes, add a 120 ohm terminator across A and B at the far
end. The connector pinout and the closed-loop motor wiring are in the hardware
notes on the project bus; this file does not restate them.

### 4. What does not port

- `prtouch_v3` pins reference the Hi nozzle_mcu (for example
  `pres_swap_pin: nozzle_mcu:PA15`). On a non-Creality host without that MCU,
  the strain-gauge probe path does not apply; use the host's own probe.
- `io_remap` runs on the Hi nozzle_mcu and is for Hi X contact-homing. It has no
  function on a host without that MCU.
- `[mcu]`, `[stepper_*]`, `[extruder]`, `[heater_bed]` pins are Hi-specific
  GD32F303 pins. On another board, use that board's pins; only the RS485 modules
  above are portable as-is.

### 5. Restart and check

```sh
systemctl restart klipper   # or your host's restart path
```

Confirm each section loads in `klippy.log` and the RS485 bus opens. With
`auto_addr`, run the addressing sequence so boxes and motors get their addresses
before first use.

## Maturity

Honest state per module, so you know what to trust on hardware:

- `serial_485`: beta, architecture-correct, the foundation the rest ride on.
- `creality_cfs`: beta, tested on stock. Canonical copy is the standalone
  creality-cfs-klipper repo; this is a bundled copy kept feature-parallel.
- `box`: pre-alpha. The 7 confirmed commands are wired; the full filament-change
  choreography is registered as stubs. Ready-time bus I/O is a known issue.
- `motor_control`: pre-alpha, scoped to the repaired printer. Boots and homes X;
  the servo provision/flash driver is not implemented. Ready-time bus I/O is a
  known issue.
- `prtouch_v3`: pre-alpha, untested on hardware, pending a supervised probe
  shakedown. The calc_z contact solve and buffer decode are verified offline.
- `steer`, `auto_addr`: source-drafted.
- `filament_rack`: alpha, intentional stub.
- `external_material`: stub.
- `io_remap`: Creality's already-open GPL Python, included verbatim.

Pre-alpha modules with ready-time bus I/O should be brought up under supervision,
not left to auto-run on an unattended printer.
