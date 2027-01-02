#!/bin/sh
# run.sh [OUTPUT_DIR]: builds and runs every case. Fails if one does. The findings in README.md are fixed.
here=$(cd "$(dirname "$0")" && pwd); out=${1:-$here/../../build/review2}; mkdir -p "$out"
for p in mismatch scale_step reject rollout wrong_horizon start_moving orbit pause hold_level queue opposed; do sh "$here/../review/build.sh" "$here/$p.cpp" "$out/$p" || exit 1; done
bad=0
r() { echo "== $*"; p=$1; shift; nice -n 10 "$out/$p" "$@" || bad=$((bad + 1)); }
r mismatch; r scale_step 1.022 0; r scale_step .978 0; r scale_step .975 1; r reject .97; r reject 1.0; r rollout 0
r wrong_horizon 1.0 8 0; r wrong_horizon 1.008 8 0; r wrong_horizon 1.008 8 1
r start_moving; r orbit; r pause; r hold_level; r queue; r opposed 1 300
echo "$bad cases failed"; [ "$bad" = 0 ]
