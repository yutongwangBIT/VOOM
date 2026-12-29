"""Table of a run_all.sh output directory against Tables I and II of the paper, with the verdicts of criterion.txt."""
import json
import os
import sys

import numpy as np

from ate import PAPER

TUM = ("fr2_desk", "fr2_person", "fr3_office")
METHODS = ("orb", "orb_nolc", "voom")
if len(sys.argv) > 2 and sys.argv[2] == "slow":
    METHODS = ("orb_slow", "orb_nolc_slow", "voom_slow")


def values(folder, key):
    out = []
    for run in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
        path = os.path.join(folder, run, "result.json")
        if os.path.exists(path):
            with open(path) as handle:
                res = json.load(handle)
            out.append(res[key] if res.get("ok") and res.get(key) is not None else np.inf)
    return out


def verdict(root, key):
    """The success rule of criterion.txt, on all frames (rmse_all) or on keyframes (rmse_kf)."""
    rows, order = [], []
    for seq, paper in PAPER.items():
        voom, nolc = (values(os.path.join(root, seq, m), key) for m in (METHODS[2], METHODS[1]))
        if not voom or not nolc:
            return None
        if np.median(voom) <= paper[2] + max(0.002, 0.25 * paper[2]):
            rows.append(seq)
        if np.median(voom) < np.median(nolc):
            order.append(seq)
    lm_data = [q for q in rows if q not in TUM]
    return [
        ("VOOM within tolerance on the 3 TUM sequences: %d of 3" % (len(rows) - len(lm_data)), len(rows) - len(lm_data) == 3),
        ("VOOM within tolerance on at least 3 of 4 LM-Data sequences: %d of 4" % len(lm_data), len(lm_data) >= 3),
        ("VOOM better than ORB-SLAM2 No LC on at least 6 of 7 sequences: %d of 7" % len(order), len(order) >= 6),
        ("the same on fr2_person", "fr2_person" in order),
    ]


def main():
    root = sys.argv[1]
    rows = order = done = 0
    for seq, paper in PAPER.items():
        med = {}
        for method, ref in zip(METHODS, paper):
            val = values(os.path.join(root, seq, method), "rmse_all")
            if not val:
                continue
            med[method] = np.median(val)
            near = med[method] <= ref + max(0.002, 0.25 * ref)
            low = med[method] < ref - max(0.002, 0.25 * ref)
            extra = {k: np.median(values(os.path.join(root, seq, method), "rmse_" + k)) for k in ("kf", "live")}
            print("%-15s %-13s paper %.4f  median %.4f [%.4f, %.4f] n=%d failed=%d  keyframes %.4f live %.4f  %s" % (
                seq, method, ref, med[method], min(val), max(val), len(val), int(np.isinf(val).sum()), extra["kf"], extra["live"],
                "lower" if low else "reproduced" if near else "NOT reproduced"))
            rows += method == METHODS[2] and near
        if METHODS[2] in med and METHODS[1] in med:
            done += 1
            order += med[METHODS[2]] < med[METHODS[1]]
            print("%-15s VOOM %s ORB-SLAM2 No LC" % (seq, "better than" if med[METHODS[2]] < med[METHODS[1]] else "NOT better than"))
    print("VOOM rows reproduced: %d of %d; ordering holds: %d of %d" % (rows, done, order, done))
    checks = verdict(root, "rmse_all")
    if checks is None:
        print("Not all seven sequences were run with both methods: no verdict")
        return 0
    print("\nSecondary, not judged: the same rules on the keyframes, which the authors evaluated (issue #14)")
    for text, met in verdict(root, "rmse_kf"):
        print("  %s: %s" % (text, "met" if met else "NOT met"))
    print("\nCriterion (all frames, see criterion.txt)")
    for text, met in checks:
        print("  %s: %s" % (text, "met" if met else "NOT met"))
    ok = all(met for _, met in checks)
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
