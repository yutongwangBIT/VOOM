"""ATE RMSE of a trajectory: SE(3) alignment without scale, nearest timestamps within 0.02 s."""
import argparse
import json
import os
import sys

import numpy as np

# sequence: RMSE (m) in Tables I and II of the paper for ORB-SLAM2, ORB-SLAM2 No LC, VOOM
PAPER = {
    "fr2_desk": (0.0087, 0.0114, 0.0080), "fr2_person": (0.0065, 0.0866, 0.0062), "fr3_office": (0.0107, 0.0113, 0.0100),
    "diamond_ground": (0.1658, 0.1665, 0.1287), "diamond_head": (0.0135, 0.0193, 0.0125),
    "diamond_walk": (0.0213, 0.0596, 0.0150), "diamond_dji": (0.0132, 0.0195, 0.0114),
}


def load(path, scale=1.0, offset=0.0):
    rows = []
    if path and os.path.exists(path):
        with open(path) as handle:
            for line in handle:
                if line.strip() and not line.startswith("#"):
                    rows.append([float(x) for x in line.replace(",", " ").split()[:8]])
    data = np.array(rows, dtype=float).reshape(-1, 8) if rows else np.zeros((0, 8))
    data = data[np.isfinite(data).all(axis=1)]
    data[:, 0] = data[:, 0] * scale + offset
    return data


def rmse(gt, est, max_dt=0.02):
    if len(est) < 3 or len(gt) < 3:
        return None, 0
    right = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    left = right - 1
    near = np.where(np.abs(gt[left, 0] - est[:, 0]) <= np.abs(gt[right, 0] - est[:, 0]), left, right)
    keep = np.abs(gt[near, 0] - est[:, 0]) <= max_dt
    a, b = est[keep, 1:4], gt[near[keep], 1:4]
    if len(a) < 3:
        return None, len(a)
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((b - cb).T.dot(a - ca))
    d = np.diag([1, 1, np.sign(np.linalg.det(u) * np.linalg.det(vt))])
    err = (a - ca).dot((u.dot(d).dot(vt)).T) + cb - b
    return float(np.sqrt((err ** 2).sum(1).mean())), len(a)


def main():
    p = argparse.ArgumentParser()
    for name in ("gt", "all", "kf", "live", "assoc", "out", "name"):
        p.add_argument("--" + name)
    p.add_argument("--time-scale", type=float, default=1.0)
    p.add_argument("--time-offset", type=float, default=0.0)
    p.add_argument("--exit-code", type=int, default=0)
    args = p.parse_args()
    gt = load(args.gt)
    if len(gt) and gt[-1, 0] > 1e10 and gt[0, 0] < 1e10 or len(gt) and gt[0, 0] > 1e12:
        gt[:, 0] *= 1e-9  # LM-Data: nanoseconds
    with open(args.assoc) as handle:
        frames = sum(1 for line in handle if line.strip())
    res = {"name": args.name, "exit_code": args.exit_code, "frames": frames}
    for key in ("all", "kf", "live"):
        est = load(getattr(args, key), args.time_scale, args.time_offset)
        if key == "live" and len(est):  # the program writes the identity for a frame without pose
            lost = (np.abs(est[:, 1:7]).sum(1) == 0) & (np.arange(len(est)) > 0)
            res["live_without_pose"] = int(lost.sum())
            est = est[~lost]
        res["n_" + key] = len(est)
        res["rmse_" + key], res["pairs_" + key] = rmse(gt, est)
    res["tracked"] = res["n_all"] / float(frames)
    checks = [
        ("the program ended normally (exit code %d)" % args.exit_code, args.exit_code == 0),
        ("at least 95 %% of the frames were tracked (%.1f %%)" % (100 * res["tracked"]), res["tracked"] >= 0.95),
        ("the trajectory could be compared with the ground truth (%d poses)" % res["pairs_all"], res["rmse_all"] is not None),
    ]
    ok = all(met for _, met in checks)
    res["ok"] = ok
    with open(args.out, "w") as handle:
        json.dump(res, handle, indent=1, sort_keys=True)
    print("[demo] " + json.dumps(res, sort_keys=True))
    for number, (text, met) in enumerate(checks, 1):
        print("[demo] criterion %d: %s: %s" % (number, text, "met" if met else "NOT met"))
    method, seq = args.name.split()
    paper = PAPER[seq][2 if method.startswith("voom") else 1 if "nolc" in method else 0]
    print("[demo] for information, not a criterion: RMSE %s m on all frames, %s m on keyframes; paper %.4f m" % (
        tuple("-" if res[k] is None else "%.4f" % res[k] for k in ("rmse_all", "rmse_kf")) + (paper,)))
    print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
