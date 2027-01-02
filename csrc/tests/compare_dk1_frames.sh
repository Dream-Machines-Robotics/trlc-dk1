#!/usr/bin/env bash
# Does a DK1 get the same frames, at the same times, as from the loop of another commit?
#
#   tests/compare_dk1_frames.sh [base]        base: a commit of this repository, default 190b09e
#                                             (the loop before it learned about other arms)
#
# It builds tests/test_dk1_frames.cpp twice, once against the loop's sources of the base commit
# and once against this tree, runs both on the virtual clock (tests/virtual_rig.h: no device,
# no real time) and compares every frame and its send time, for three runs:
#   - the plain run and the run with faults (refused writes in the warm-up, damping mode,
#     comm loss after 50 cycles without a write, error resets): they must be the same.
#   - the run in which the board takes no frame for 30 cycles while the targets move. Against
#     a loop from before the rule "a joint goes on from the last target its motor was sent"
#     (190b09e is one) this run differs on purpose. Then it is reported as an EXPECTED
#     DIFFERENCE, and checked to be that one: the same frames up to the gap, a step over the
#     speed cap from the base, none from this tree.
# It also checks that the loop of the base writes the checked-in records of the first two
# runs (tests/dk1_frames.golden, tests/dk1_frames_faults.golden) again, when the base is the
# commit those records are from, and that this tree writes the third (dk1_frames_refused.golden).
#
# Needs Linux on x86-64, g++, git, and MuJoCo's headers and library:
#   MUJOCO_DIR   the folder of the mujoco Python package (with include/ and libmujoco.so.*).
#                Default: asked from python3 (`import mujoco`).
#   BASE_CSRC    a folder with the base commit's csrc/ already in it, for a machine without
#                the repository's history. Then [base] is only the name in the output.
# It ends with 0 when every frame and send time is the same or differs only in the expected
# way, with 1 when not.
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

RUNS="plain faults refused"
for name in base tree; do
    for run in $RUNS; do
        arg="$run"; [ "$run" != plain ] || arg=""
        "$OUT/$name" --dump "$OUT/$name.$run.txt" $arg > "$OUT/$name.$run.out" 2>/dev/null
        "$OUT/$name" --dump "$OUT/$name.$run.again.txt" $arg >/dev/null 2>&1
        if ! cmp -s "$OUT/$name.$run.txt" "$OUT/$name.$run.again.txt"; then
            echo "The loop of $name gave two different runs ($run): the comparison means nothing." >&2
            exit 1
        fi
    done
done
for run in faults refused; do
    if cmp -s "$OUT/tree.plain.txt" "$OUT/tree.$run.txt"; then
        echo "The run '$run' is the same as the plain one: it compares nothing." >&2
        exit 1
    fi
done

# The checked-in records: the first two are the base's when the base is 190b09e, the third is
# this tree's.
record() {  # name, run, checked-in file
    local arg="$2"; [ "$2" != plain ] || arg=""
    "$OUT/$1" --write "$OUT/record" $arg >/dev/null 2>&1
    cmp -s "$OUT/record" "$HERE/$3"
}
if [ "$BASE" = "190b09e" ]; then
    if record base plain dk1_frames.golden && record base faults dk1_frames_faults.golden; then
        echo "The loop of $BASE writes the checked-in records (tests/dk1_frames.golden, tests/dk1_frames_faults.golden) again."
    else
        echo "DIFFERENT: the loop of $BASE does not write the checked-in records (tests/dk1_frames.golden, tests/dk1_frames_faults.golden)." >&2
        exit 1
    fi
fi
if record tree refused dk1_frames_refused.golden; then
    echo "This tree writes the checked-in record of the run with refused writes (tests/dk1_frames_refused.golden) again."
else
    echo "DIFFERENT: this tree does not write the checked-in record of the run with refused writes (tests/dk1_frames_refused.golden)." >&2
    exit 1
fi

frames() { wc -l < "$OUT/$1.$2.txt" | tr -d ' '; }
different() {  # run, its name in words
    echo "DIFFERENT ($2): this tree against the loop of $BASE ($(frames base "$1") and $(frames tree "$1") frames)."
    echo "Each line: thread (M start and stop, L the loop), cycle, time in ns, the frame's bytes. First differences:"
    diff "$OUT/base.$1.txt" "$OUT/tree.$1.txt" | head -40
}
rc=0
if cmp -s "$OUT/base.plain.txt" "$OUT/tree.plain.txt"; then
    echo "SAME: all $(frames tree plain) frames and their send times, this tree against the loop of $BASE."
else
    different plain "the plain run"; rc=1
fi
if cmp -s "$OUT/base.faults.txt" "$OUT/tree.faults.txt"; then
    echo "SAME: all $(frames tree faults) frames of the run with faults (refused writes in the warm-up, damping mode, comm loss, error resets)."
else
    different faults "the run with faults"; rc=1
fi

# The run in which the board takes no frame for a while. Its cycles come from the test
# itself (test_dk1_frames.cpp): the first cycle the board takes frames again, and the cycle
# in which the loop gives up on a silent bus, from which two loops send the same again.
# A line's frame is the serial board's: the CAN id in its hex characters 27 to 34 (low byte
# first), the motor command's 8 bytes from character 43 (position, speed, kp from 50).
GAP_END="$(awk '$1 == "refused-cycles" { print $3 }' "$OUT/tree.refused.out")"
SAME_FROM="$(awk '$1 == "refused-cycles" { print $4 }' "$OUT/tree.refused.out")"
if [ -z "$GAP_END" ] || [ -z "$SAME_FROM" ]; then
    echo "The test did not say in which cycles the board takes no frame: the comparison means nothing." >&2
    exit 1
fi
before() { awk -v g="$GAP_END" '$2 < g' "$OUT/$1.refused.txt"; }
after() { awk -v g="$SAME_FROM" '$2 >= g' "$OUT/$1.refused.txt"; }
# Every frame that is not the loop's command to one of the six joints: the gripper's, the
# board's own, the ones of start and stop. They are the same over the whole run.
others() { awk '!($1 == "L" && substr($4, 27, 8) ~ /^0[1-6]000000$/)' "$OUT/$1.refused.txt"; }
# The first cycle after the gap in which a joint gets a damping command (kp 0).
damping_from() {
    awk -v g="$GAP_END" -v e="$SAME_FROM" '$1 == "L" && $2 >= g && $2 < e && substr($4, 27, 8) ~ /^0[1-6]000000$/ \
        && substr($4, 50, 3) == "000" { print $2; exit }' "$OUT/$1.refused.txt"
}
step() { awk '$1 == "biggest-step" { print $2 }' "$OUT/$1.refused.out"; }
joint() { awk '$1 == "biggest-step" { print $3 }' "$OUT/$1.refused.out"; }
within_cap() { awk -v s="$1" 'BEGIN { exit !(s != "" && s <= 1.05) }'; }
if cmp -s "$OUT/base.refused.txt" "$OUT/tree.refused.txt"; then
    echo "SAME: all $(frames tree refused) frames of the run in which the board takes no frame for 30 cycles."
    if ! within_cap "$(step tree)"; then
        echo "DIFFERENT from what is wanted: after the gap joint $(joint tree) is asked for $(step tree) times its speed cap in one cycle, by both." >&2
        rc=1
    fi
elif cmp -s <(before base) <(before tree) && [ -n "$(after tree)" ] && cmp -s <(after base) <(after tree) \
    && [ -n "$(others tree)" ] && cmp -s <(others base) <(others tree) && [ -z "$(damping_from tree)" ] \
    && within_cap "$(step tree)" && ! within_cap "$(step base)"; then
    echo "EXPECTED DIFFERENCE, no fault (the run in which the board takes no frame for 30 cycles):"
    echo "  the same $(before tree | wc -l | tr -d ' ') frames up to the first one the board takes again. Then the loop of $BASE asks"
    echo "  joint $(joint base) for $(step base) times its speed cap in one cycle, all the way its target moved meanwhile."
    echo "  This tree asks no joint for more than its speed cap (the most: $(step tree) times, joint $(joint tree)): it goes"
    echo "  on from the last target the motor was sent. A DK1 gets this rule on purpose."
    echo "  The same over the whole run: the $(others tree | wc -l | tr -d ' ') frames that are no joint command (the gripper's, start and stop)."
    echo "  The same again from cycle $SAME_FROM on, when the bus is silent and the loop gives up: all $(after tree | wc -l | tr -d ' ') frames."
    if [ -n "$(damping_from base)" ]; then
        echo "  In between the joints' commands differ: the loop of $BASE switches to damping mode in cycle $(damping_from base)"
        echo "  after its step and stays there. This tree never does."
    fi
else
    different refused "the run with refused writes, and not in the expected way"
    echo "Expected: the same frames before cycle $GAP_END, then a step over the speed cap from the loop of $BASE" \
        "(it asks for $(step base) times the cap) and none from this tree (it asks for $(step tree) times)," \
        "no damping mode in this tree, the same frames that are no joint command over the whole run," \
        "and all frames the same again from cycle $SAME_FROM on."
    rc=1
fi
exit "$rc"
