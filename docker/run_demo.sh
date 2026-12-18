#!/bin/bash
# DFR-FastMOT headless demo: track all KITTI training sequences from the bundled
# pretrained detections and compare with the upstream tracking outputs.
set -u
REPO=${DFR_REPO:-/dfr}
OUT=${DFR_OUT:-$HOME/tracking}     # = upstream hard-coded output path (symlink)
SEQS=${DFR_SEQS:-"0000 0001 0002 0003 0004 0005 0006 0007 0008 0009 0010 0011 0012 0013 0014 0015 0016 0017 0018 0019 0020"}
LOGDIR=$(mktemp -d)
mkdir -p "$OUT"

echo "[demo] 1/2 upstream unit test (test/KF_test.cpp)"
"$REPO/build/TestTracker3D" > "$LOGDIR/kf_test.txt" 2>&1
kf_rc=$?
tail -n 5 "$LOGDIR/kf_test.txt"
echo "[demo] TestTracker3D exit code $kf_rc"

echo "[demo] 2/2 tracking from bundled det_2d/det_3d detections"
total_frames=0; total_ms=0
for s in $SEQS; do
    rm -f "$OUT/$s.txt"   # upstream appends
    "$REPO/build/dfr_headless" "$s" "$REPO/src/advanced_detection/det_2d" \
        "$REPO/src/advanced_detection/det_3d" > "$LOGDIR/$s.log" 2> "$LOGDIR/$s.err"
    rc=$?
    line=$(grep '^\[dfr\]' "$LOGDIR/$s.err")
    echo "$line (exit $rc)"
    [ $rc -eq 0 ] || { echo "[demo] RESULT: FAIL (sequence $s crashed)"; exit 1; }
    f=$(echo "$line" | awk '{print $5}'); ms=$(echo "$line" | awk '{print $NF}')
    total_frames=$((total_frames + f)); total_ms=$(awk -v a="$total_ms" -v b="$ms" 'BEGIN{print a+b}')
done
echo "[demo] total frames $total_frames, association+memory+KF time $(awk -v a="$total_ms" 'BEGIN{printf "%.3f", a/1000}') s"

# shellcheck disable=SC2086
python3 -I "$REPO/docker/compare_tracks.py" "$OUT" "$REPO/src/tracking" $SEQS
cmp_rc=$?
if [ $kf_rc -eq 0 ] && [ $cmp_rc -eq 0 ]; then
    echo "[demo] RESULT: PASS (outputs identical to upstream src/tracking)"
else
    echo "[demo] RESULT: FAIL (kf_test=$kf_rc compare=$cmp_rc)"
    exit 1
fi
