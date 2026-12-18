#!/bin/bash
# Extended feature regression for ECC, PQC extensions, big-number and modinv paths.
set -e
cd "$(dirname "$0")/../.."
VERILATOR="${VERILATOR:-verilator}"
FLAGS="--binary --timing -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-LATCH -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-BLKSEQ"
for tb in tb_bigop tb_ecc_curve tb_ecc_sm2 tb_pqc_ext tb_max_words tb_modinv; do
  rm -rf "obj_${tb}"
  CXXFLAGS="--std=c++20 -DVL_TIME_CONTEXT" "$VERILATOR" $FLAGS \
    --Mdir "obj_${tb}" --top-module "$tb" -f filelist.f -Irtl \
    +incdir+verify/extended "verify/extended/${tb}.sv" -o "sim_${tb}"
  timeout 180 "./obj_${tb}/sim_${tb}" | tee "verify/extended/${tb}.log"
done
