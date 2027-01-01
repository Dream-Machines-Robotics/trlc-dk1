#!/usr/bin/env bash
# Does a DK1 get the same frames, at the same times, as from the loop of another commit?
#
#   tests/compare_dk1_frames.sh [base]        base: a commit of this repository, default 190b09e
#                                             (the loop before it learned about other arms)
#
# It builds tests/test_dk1_frames.cpp twice, once against the loop's sources of the base commit
# and once against this tree, runs both on the virtual clock (tests/virtual_rig.h: no device,
# no real time) and compares every frame and its send time. It also checks that the loop of
# the base writes the checked-in record (tests/dk1_frames.golden) again, when the base is the
# commit that record is from.
#
# Needs Linux on x86-64, g++, git, and MuJoCo's headers and library:
#   MUJOCO_DIR   the folder of the mujoco Python package (with include/ and libmujoco.so.*).
#                Default: asked from python3 (`import mujoco`).
#   BASE_CSRC    a folder with the base commit's csrc/ already in it, for a machine without
#                the repository's history. Then [base] is only the name in the output.
# It ends with 0 when every frame and send time is the same, with 1 when not.
set -euo pipefail

BASE="${1:-190b09e}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CSRC="$(dirname "$HERE")"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

if [ -z "${MUJOCO_DIR:-}" ]; then
    MUJOCO_DIR="$(python3 -c 'import mujoco, os; print(os.path.dirname(mujoco.__file__))' 2>/dev/null || true)"
fi
LIB="$(ls "${MUJOCO_DIR:-/nonexistent}"/libmujoco.so.* 2>/dev/null | head -1 || true)"
if [ -z "$LIB" ] || [ ! -f "$MUJOCO_DIR/include/mujoco/mujoco.h" ]; then
    echo "MuJoCo not found. Set MUJOCO_DIR to the folder of the mujoco Python package." >&2
    exit 2
fi

if [ -n "${BASE_CSRC:-}" ]; then
    BASE_DIR="$BASE_CSRC"
else
    mkdir -p "$OUT/base"
    git -C "$(dirname "$CSRC")" archive "$BASE" csrc | tar -x -C "$OUT/base"
    BASE_DIR="$OUT/base/csrc"
fi

# name, folder of the loop's sources. The test and its rig are this tree's for both, and the
# rig takes the place of serial_port.cpp.
build() {
    local sources=()
    for f in control_loop.cpp rt_utils.cpp gravity_comp.cpp can_bus.cpp; do
        [ -f "$2/$f" ] && sources+=("$2/$f")
    done
    g++ -std=c++17 -O2 -UNDEBUG -w -I"$2" -I"$MUJOCO_DIR/include" "$HERE/test_dk1_frames.cpp" "${sources[@]}" \
        -L"$MUJOCO_DIR" -l:"$(basename "$LIB")" -lpthread -ldl -Wl,-rpath,"$MUJOCO_DIR" -o "$OUT/$1"
}
build base "$BASE_DIR"
build tree "$CSRC"

for name in base tree; do
    "$OUT/$name" --dump "$OUT/$name.txt" >/dev/null 2>&1
    "$OUT/$name" --dump "$OUT/$name.again.txt" >/dev/null 2>&1
    if ! cmp -s "$OUT/$name.txt" "$OUT/$name.again.txt"; then
        echo "The loop of $name gave two different runs: the comparison means nothing." >&2
        exit 1
    fi
done

if [ "$BASE" = "190b09e" ]; then
    "$OUT/base" --write "$OUT/golden" >/dev/null 2>&1
    if cmp -s "$OUT/golden" "$HERE/dk1_frames.golden"; then
        echo "The loop of $BASE writes the checked-in record (tests/dk1_frames.golden) again."
    else
        echo "DIFFERENT: the loop of $BASE does not write the checked-in record (tests/dk1_frames.golden)." >&2
        exit 1
    fi
fi

FRAMES="$(wc -l < "$OUT/tree.txt" | tr -d ' ')"
if cmp -s "$OUT/base.txt" "$OUT/tree.txt"; then
    echo "SAME: all $FRAMES frames and their send times, this tree against the loop of $BASE."
    exit 0
fi
echo "DIFFERENT: this tree against the loop of $BASE ($(wc -l < "$OUT/base.txt" | tr -d ' ') and $FRAMES frames)."
echo "Each line: thread (M start and stop, L the loop), cycle, time in ns, the frame's bytes. First differences:"
diff "$OUT/base.txt" "$OUT/tree.txt" | head -40
exit 1
