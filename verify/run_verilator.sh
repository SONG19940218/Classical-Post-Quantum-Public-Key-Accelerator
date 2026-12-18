#!/bin/bash
# Architecture regression for pka_pqc_ip_top and its unit blocks.
set -e
cd "$(dirname "$0")/.."
VERILATOR="${VERILATOR:-verilator}"
FLAGS="--binary --timing -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-LATCH -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-BLKSEQ"
for tb in tb_mem_subsys tb_key_mon tb_hash tb_seq tb_coeff tb_ntt tb_fft tb_scalar tb_top tb_top_cmd; do
  rm -rf "obj_${tb}"
  CXXFLAGS="--std=c++20 -DVL_TIME_CONTEXT" "$VERILATOR" $FLAGS \
    --Mdir "obj_${tb}" --top-module "$tb" -f filelist.f -Irtl \
    "verify/${tb}.sv" -o "sim_${tb}"
  timeout 60 "./obj_${tb}/sim_${tb}" | tee "verify/${tb}.log"
done
