#!/usr/bin/env bash
# Standard-vector regression (Verilator)
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
VERILATOR="${VERILATOR:-verilator}"
export CXXFLAGS="--std=c++20 -DVL_TIME_CONTEXT"
FLAGS="--binary --timing -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-LATCH -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-BLKSEQ"
for tb in scalar ntt coeff fft hash; do
    echo "=== BUILD tb_std_${tb} ==="
    rm -rf "obj_std_${tb}"
    "$VERILATOR" $FLAGS --Mdir "obj_std_${tb}" --top-module "tb_std_${tb}" \
        -f filelist.f -Irtl "verify/standard/tb_std_${tb}.sv" -o "sim_std_${tb}" >/dev/null 2>"verify/standard/build_${tb}.err"
    if [ ! -x "obj_std_${tb}/sim_std_${tb}" ]; then
        echo "BUILD FAILED: $tb"; head -20 "verify/standard/build_${tb}.err"; continue
    fi
    echo "=== RUN tb_std_${tb} ==="
    timeout 180 "./obj_std_${tb}/sim_std_${tb}" > "verify/standard/std_${tb}.log" 2>&1
    grep -E '^STD_SUMMARY|^STD_FAIL|^FAIL coeff_cmd|^TIMEOUT' "verify/standard/std_${tb}.log" || true
done
