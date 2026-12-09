#!/usr/bin/env bash
# build_hal.sh -- build the HAL shared-generator + Focal Point Engine image on
# the lab tower (Quartus II 13.1, command line), starting from the calibrated
# stock project that is already there.
#
#   ./build_hal.sh [options]
#     --stock DIR    stock project folder
#                    (default ~/Desktop/SonicSurface/Firmware/FPGA primary)
#     --x MM --y MM --z MM    power-up focal point in mm (default 0 80 0);
#                    y = distance out from the array face
#     --twin 0|1     twin trap signature (default 0 = plain focus)
#     --no-engine    shared generators only (stream path, behaves like stock)
#     --out DIR      project folder to create (default ./quartus_tower)
#     --program      load the result into the FPGA over JTAG as .sof (volatile:
#                    a power cycle goes back to the image in flash)
#
# The board calibration comes from the stock project's src/Distribute.vhd:
# cal_from_vhd.py turns it into hal_cal.hex, which both the new Distribute
# (stream path) and the engine read.
#
# With the engine, AllChannels and Distribute are both replaced:
#   AllChannels_shared.v  shared generators + engine (power-up and live points)
#   Distribute_hal.v      stock UART byte handling + the 252 focal point command
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
Q=${QUARTUS_BIN:-$HOME/altera/13.1/quartus/bin}
STOCK="$HOME/Desktop/SonicSurface/Firmware/FPGA primary"
X=0; Y=80; Z=0; TWIN=0; ENGINE=1; OUT="$HERE/quartus_tower"; PROGRAM=0
while [ $# -gt 0 ]; do
    case "$1" in
        --stock) STOCK="$2"; shift ;;
        --x) X="$2"; shift ;;
        --y) Y="$2"; shift ;;
        --z) Z="$2"; shift ;;
        --twin) TWIN="$2"; shift ;;
        --no-engine) ENGINE=0 ;;
        --out) OUT="$2"; shift ;;
        --program) PROGRAM=1 ;;
        *) echo "unknown option $1"; exit 1 ;;
    esac
    shift
done

# mm -> 1/16 mm, checked against the engine's input ranges
read FX FY FZ < <(python3 - "$X" "$Y" "$Z" <<'EOF'
import sys
x, y, z = (round(float(v) * 16) for v in sys.argv[1:4])
assert -2048 <= x <= 2047 and -2048 <= z <= 2047, "x, z must be within +-128 mm"
assert 0 <= y <= 4095, "y must be 0..255.9 mm"
print(x, y, z)
EOF
)

echo "stock project : $STOCK"
echo "output        : $OUT"
[ $ENGINE = 1 ] && echo "power-up focus: ($X, $Y, $Z) mm = ($FX, $FY, $FZ) LSB, twin=$TWIN; live points over UART (252)" \
                || echo "engine        : off (shared generators only)"

mkdir -p "$OUT"
cp -r "$STOCK/src" "$OUT/"
cp "$STOCK"/QuadrupleBuffer.qpf "$STOCK"/QuadrupleBuffer.qsf "$OUT/"
cp "$STOCK"/*.bsf "$STOCK"/*.inc "$STOCK"/*.qip "$OUT/" 2>/dev/null || true
cp "$STOCK"/*.qdf "$OUT/" 2>/dev/null || true

python3 "$HERE/model/cal_from_vhd.py" "$OUT/src/Distribute.vhd" "$OUT/hal_cal.hex"

# swap the stock AllChannels (256 PhaseLines) for the new one; with the engine
# also swap Distribute (live focal point command)
cd "$OUT"
sed -i '/src\/PhaseLine.vhd/d; /src\/Mux8.vhd/d; /src\/AllChannels.vhd/d; /# --- HAL/,$d' QuadrupleBuffer.qsf
[ $ENGINE = 1 ] && sed -i '/src\/Distribute.vhd/d' QuadrupleBuffer.qsf
REL=$(python3 -c "import os,sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))" "$HERE/rtl" "$OUT")
{
echo   # the stock .qsf has no newline at the end
echo "# --- HAL: AllChannels replaced by shared generators + Focal Point Engine (build_hal.sh) ---"
for f in AllChannels_shared.v shared_gen.v focal_engine.v isqrt_pipe.v; do
    echo "set_global_assignment -name VERILOG_FILE $REL/$f"
done
if [ $ENGINE = 1 ]; then
    echo "set_global_assignment -name VERILOG_FILE $REL/Distribute_hal.v"
    echo "set_global_assignment -name VERILOG_MACRO \"HAL_ENGINE=1\""
    echo "set_global_assignment -name VERILOG_MACRO \"HAL_FX=$FX\""
    echo "set_global_assignment -name VERILOG_MACRO \"HAL_FY=$FY\""
    echo "set_global_assignment -name VERILOG_MACRO \"HAL_FZ=$FZ\""
    echo "set_global_assignment -name VERILOG_MACRO \"HAL_TWIN=$TWIN\""
fi
echo "set_global_assignment -name SDC_FILE hal_full.sdc"
} >> QuadrupleBuffer.qsf

cat > hal_full.sdc <<'EOF'
create_clock -name CLK -period 20.000 [get_ports CLK]
derive_pll_clocks
create_clock -name cnt7 -period 25000.000 [get_registers {*sCounter[7]}]
derive_clock_uncertainty
EOF

"$Q/quartus_sh" --flow compile QuadrupleBuffer
"$Q/quartus_cpf" -c -d EPCS16 -s EP4CE6 output_files/QuadrupleBuffer.sof hal.jic

echo
echo "================ result ================"
cat output_files/QuadrupleBuffer.fit.summary | grep -E "Total logic|Total registers|memory bits|Multiplier"
grep -A6 "Fmax Summary" output_files/QuadrupleBuffer.sta.rpt | grep MHz | head -3 || true
echo "sof: $OUT/output_files/QuadrupleBuffer.sof"
echo "jic: $OUT/hal.jic"

if [ $PROGRAM = 1 ]; then
    "$Q/quartus_pgm" -c USB-Blaster -m JTAG -o "p;output_files/QuadrupleBuffer.sof"
    echo "loaded as .sof (power cycle returns to the flash image)"
fi
