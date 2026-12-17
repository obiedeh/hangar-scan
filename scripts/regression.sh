#!/usr/bin/env bash
# One pass over every case quoted in the README and the write-up, with the single default configuration.
# Usage: bash scripts/regression.sh [out_prefix] [parallel runs]     then: python scripts/scorecard.py <out_prefix>
set -u
export P=${1:-runs/reg}; N=${2:-1}
mkdir -p "$P"
run() { name=$1; shift; python3 -u -W ignore run_sim.py --hangar data/Hangar_model.stl --out "$P/$name" "$@" > "$P/$name.log" 2>&1; echo "$name exit $?"; }
export -f run
B="--object data/b787_10.stl"; T="--object tests/objects"
printf '%s\n' \
  "787 $B" \
  "787_A $B --yaw 8 --shift 1.5 -1 0 --seed 11" \
  "787_B $B --yaw 180 --shift -2 2 0 --seed 23" \
  "787_seed2 $B --seed 101" \
  "787_C $B --yaw -6 --shift -1 1 0 --seed 55" \
  "787_D $B --yaw 174 --shift 1 1 0 --seed 202" \
  "hull_block $T/hull_block.stl --yaw 70" \
  "blade $T/blade_on_stands.stl --yaw 25" \
  "flat_plate $T/flat_plate.stl" \
  "small_bracket $T/small_bracket.stl" \
  "tiny_part $T/tiny_part.stl" \
  "table --object data/test_table.stl" \
  "torus --object data/test_torus.stl" \
  "tiny_moved $T/tiny_part.stl --yaw 30 --shift -40 45 0 --seed 5" \
  | xargs -P "$N" -I{} bash -c 'run {}'
