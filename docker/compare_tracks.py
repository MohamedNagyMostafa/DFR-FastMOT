"""Compare KITTI-format tracking outputs with the reference files shipped upstream.

Usage: python3 compare_tracks.py <our_dir> <reference_dir> <seq> [<seq> ...]
A reference file holding several appended runs is compared on its last run.
Prints one line per sequence and a final summary; exit code 0 if every
sequence with a reference file matches line by line (numeric tolerance 1e-3).
"""
import os
import sys


def load(path):
    with open(path, encoding="utf-8") as fh:
        return [ln.split() for ln in fh if ln.strip()]


def last_run(rows):
    """Upstream appends to its output file, so a reference may hold several
    concatenated runs; keep the last one (frame ids restart at a lower value)."""
    start = 0
    for i in range(1, len(rows)):
        if int(rows[i][0]) < int(rows[i - 1][0]):
            start = i
    return rows[start:], (start > 0)


def same_row(a, b, tol=1e-3):
    if len(a) != len(b):
        return False
    for x, y in zip(a, b):
        if x == y:
            continue
        try:
            if abs(float(x) - float(y)) > tol * max(1.0, abs(float(y))):
                return False
        except ValueError:
            return False
    return True


def main(argv):
    ours_dir, ref_dir, seqs = argv[1], argv[2], argv[3:]
    compared = matched = 0
    total_rows = 0
    for seq in seqs:
        ref_path = os.path.join(ref_dir, seq + ".txt")
        our_path = os.path.join(ours_dir, seq + ".txt")
        ours = load(our_path) if os.path.exists(our_path) else []
        total_rows += len(ours)
        if not os.path.exists(ref_path):
            print(f"[compare] {seq}: {len(ours)} rows, no upstream reference file")
            continue
        ref, appended = last_run(load(ref_path))
        compared += 1
        same = sum(1 for a, b in zip(ours, ref) if same_row(a, b))
        ok = len(ours) == len(ref) and same == len(ref)
        matched += ok
        ids = {r[1] for r in ours}
        print(f"[compare] {seq}: ours {len(ours)} rows / {len(ids)} track ids, "
              f"reference {len(ref)} rows{' (last of several appended runs)' if appended else ''}, identical rows {same} -> {'MATCH' if ok else 'DIFF'}")
    print(f"[compare] {matched}/{compared} sequences identical to upstream outputs; {total_rows} rows written")
    return 0 if compared and matched == compared else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
