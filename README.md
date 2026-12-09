# HAL SonicSurface FPGA

Replacement FPGA firmware for the open-source
[SonicSurface](https://www.instructables.com/SonicSurface-Phased-array-for-Levitation-Mid-air-T)
16x16 ultrasonic phased array (40 kHz) by UpnaLab (Morales et al., "Generating
Airborne Ultrasonic Amplitude Patterns Using an Open Hardware Phased Array",
*Appl. Sci.* 11, 2981 (2021), doi:[10.3390/app11072981](https://doi.org/10.3390/app11072981)).
The board, the transducer drivers and the base Quartus project (UART reader, clocking,
calibration, output stage) are theirs. This repo replaces two blocks of that project.
The 256 per-channel phase generators become 32 time-shared ones, and a pipelined
focal-point engine is added. The FPGA can then compute a levitation trap from an
8-byte coordinate command, instead of the PC sending all 256 phases every frame.

## RTL modules (`fpga/rtl/`)

| File | What it does |
|---|---|
| `shared_gen.v` | 32 time-shared phase generators reading a 2-bank block-RAM phase table (replaces the stock 256 PhaseLines) |
| `focal_engine.v` | 21-stage pipeline: focal point in, 256 five-bit phases out, 27.1 µs per update |
| `isqrt_pipe.v` | 16-stage restoring square root, one result per clock |
| `AllChannels_shared.v` | Drop-in replacement for stock AllChannels (generators + engine + power-up trap) |
| `Distribute_hal.v` | Drop-in replacement for stock Distribute, adding the 8-byte focal-point command |

`cal_zero.hex` is the default (all-zero) calibration table for `focal_engine.v`.
The real board calibration (`hal_cal.hex`) is generated at build time from the stock
project's `Distribute.vhd` by `fpga/model/cal_from_vhd.py`.

## Results (Cyclone IV EP4CE6, Quartus II 13.1)

| Build | Logic elements |
|---|---|
| Stock SonicSurface | 5,962 (95%) |
| Shared generators only | 842 (13%) (separate build, reproducible with `./build_hal.sh --no-engine`) |
| Final build (generators + focal engine) | 2,012 (32%) |

- Fmax ~75.7 MHz against a 10.24 MHz system clock.
- Trap update rate: ~80/s with PC-computed 259-byte frames, 1,000/s with FPGA-computed 8-byte points.

## Building

You need the stock SonicSurface Quartus project (the `FPGA primary` folder) and
Quartus II 13.1. `build_hal.sh` copies the stock project into `fpga/quartus_tower/`
and swaps in the HAL modules. It then compiles the project and writes `hal.jic` for
the EPCS16 configuration flash.

```
cd fpga
./build_hal.sh --stock "<path to FPGA primary>" --y 93.6
```

The flashed build used a power-up trap at (0, 93.6, 0) mm. The script's default is
y = 80. Other options: `--x`, `--z`, `--twin 0|1`, `--no-engine` (shared generators
only), `--out DIR`, `--program` (load the `.sof` over JTAG; this is volatile).
`--stock` sets the path to the stock project. Set `QUARTUS_BIN` to the Quartus bin
folder if it isn't at `~/altera/13.1/quartus/bin`.

Programming `hal.jic` into the flash worked from the Quartus 25.1 Programmer on
Windows, not from Quartus 13.1 on Linux.

## Focal-point command

8 bytes over UART (230400 8N1):

```
252, x_hi, x_lo, y_hi, y_lo, z_hi, z_lo, flags
```

- Coordinates are in 1/16 mm, as 12-bit values split into 6-bit halves
  (`hi = v >> 6`, `lo = v & 0x3F`). x and z are signed (two's complement,
  ±128 mm). y is 0 to 255.9 mm out from the array face.
- `flags` bit 0 = twin trap.
- The stock phase-frame path (`254`, 256 phase bytes, `253`) still works unchanged.

## Demo videos

<table>
  <tr>
    <td width="50%" align="center"><b>Stock setup: PC computes the phases</b><br>top reliable speed, ~80 trap updates/s</td>
    <td width="50%" align="center"><b>New flash: FPGA computes the phases</b><br>top reliable speed, 1,000 trap updates/s</td>
  </tr>
  <tr>
    <td><video src="https://github.com/user-attachments/assets/5f711353-49dc-4323-a9e1-b80c2a12e9d7" controls muted width="100%"></video></td>
    <td><video src="https://github.com/user-attachments/assets/f8f9fd45-a75f-4a71-8037-84800b8ba57e" controls muted width="100%"></video></td>
  </tr>
  <tr>
    <td colspan="2" align="center">Same bead, same 40 mm-radius circle, same session; only the update path changed. The new build moves the bead about <b>3× faster</b>.</td>
  </tr>
</table>

## Python control script (`python/`)

```
cd python
pip install -r requirements.txt
python hal_move.py --y 93.6            # PC computes phases, 259-byte frames
python hal_move.py --y 93.6 --points   # FPGA computes phases, 8-byte points
```

Add `--mock` to run without hardware. `--port` sets the serial port
(default `/dev/ttyUSB0`).

The script holds a focus at the home point. Then type:

```
x 10        out 10 mm along +x and back home   (x -10 for -x)
z 10        same along z
y -10       move 10 mm down (toward the array) and STAY there; y 10 = up
c 10        circle, radius 10 mm, around home  (c 10 3 = three laps)
s 10        square, 10 mm side, around home
8 10        figure-eight, 10 mm half-width
g X Y Z     go to a point and stay there
h           back home
v 5         set the base speed in mm/s (default 5)
p           print the current position
q           quit (ALL OFF)
```

To change the speed of a single move, add `s N` (N times slower) and/or `f N`
(N times faster) after the command, e.g. `c 15 s 5` or `x 10 f 3`. Ctrl+C turns
all outputs off and exits. Coordinates are in mm, with the origin at the centre of
the array face and +Y pointing out of the array.
