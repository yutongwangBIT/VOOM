---
venue: ICRA
year: 2024
repo: yutongwangBIT__VOOM
url: https://github.com/yutongwangBIT/VOOM
commit: c8a9b1b
paper: "VOOM: Robust Visual Object Odometry and Mapping using Hierarchical Landmarks"
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/
base_image: ubuntu:18.04
gpu_required: "no"
data: "bundled detections; downloaded TUM RGB-D (3 sequences, 6.0 GB) and LM-Data Diamond (4 noise-free sequences, 3.3 GB)"
demo: "VOOM and ORB-SLAM2 (with and without loop closing) on the 7 sequences with shipped detections, ATE RMSE against Tables I and II"
run_command: "docker build -t osrr/yutongwangbit__voom:demo . && docker/fetch_data.sh <data> fr3_office && docker run --rm --init -v <data>:/data:ro osrr/yutongwangbit__voom:demo"
result: partial
result_detail: "VOOM within tolerance of the paper on 3 of 7 sequences; better than ORB-SLAM2 without loop closing on 4 of 7 as shipped, 5 of 7 fed slowly; the 92.8 % gain on fr2_person did not appear (0.0065 against 0.0063 m, paper 0.0062 against 0.0866)"
fixes: "viewer off; libsqlite3-dev for dlib; C++17 exception specification in the dlib header; ORB-SLAM2: unistd.h, BOM, allocator type, 8-bit image loading, ray depth to z depth"
image_size: 1.7 GB
build_minutes: 11
work_minutes: 638
date: "2026-12-28"
---

## Summary

VOOM builds and runs on all seven sequences whose detections are in the repository. By the criterion written before the first
run the result is **partial**: 3 of 7 VOOM rows are within tolerance and VOOM beats ORB-SLAM2 without loop closing (No LC) on
4 of 7 sequences (5 of 7 when frames are fed slowly); the criterion asked for 6 of 7 with fr2_person.
The largest gain in the paper, fr2_person (No LC 0.0866 m, VOOM 0.0062 m), did not appear: our No LC gets 0.0063 m.

## Repository

ORB-SLAM2/OA-SLAM code with an object layer. No network has to run. Loop closing is really off, as the paper says: the thread is commented
out in `System.cc`. Only that thread fills the keyframe database, so relocalisation always has 0 candidates and
a tracking loss is final. `script` contains an unresolved merge conflict. A comment in `Tracking.cc` gives different
filter thresholds for Diamond (`0.2, 300, 0.3, 5, 0.4`) and TUM fr2 (`0.2, 300, 0.1, 10, 0.4`). The compiled code (score 0.2, area 300, box against
ellipse 0.2, border check commented out, duplicates 0.3 and 0.6) is neither of them, so it may not match every row of the paper. No tuning was done.

## Steps

1. Data: 9.3 GB, no login. LM-Data is "for research use only". The paper does not say whether it used the noisy or the noise-free LM-Data;
   the noise-free archives were used (the noisy ones exceed the download limit).
2. Image on Ubuntu 18.04 with Pangolin 0.6. Two build errors: `ISO C++1z does not allow dynamic exception specifications` (dlib header) and
   a missing `libsqlite3.so`. All changes are made at build time (`docker/patch_*.sh`); tracked files are untouched.
3. Baseline: ORB-SLAM2 f2e6f51 with VOOM's camera files. No LC skips the same two lines VOOM comments out (thread start, keyframe hand-over).
   LM-Data stores ray distance; VOOM converts it to z depth, and the baseline now does the same.
4. Metric: own script, SE(3) without scale, 0.02 s association, refined trajectory of all tracked frames (`SaveTrajectoryTUM`, present in both
   code bases). A run with under 95 % of frames tracked counts as failed. The paper does not say which trajectory it scores;
   the authors say in issue #14 that they used the keyframe file and evo (we saw this only on 2026-12-29).
5. Our own error, corrected: the first 20 ORB-SLAM2 runs on Head and MAV were invalid (16-bit colour images loaded unconverted). Loader
   fixed, runs repeated.
6. As shipped, VOOM feeds frames without pacing. With 2 CPUs it often lost tracking on LM-Data, so a second set was run with at least 0.15 s per
   frame for VOOM and No LC. This was added after a smoke test and before reading the main results (dated in `docker/criterion.txt`).

## Result

Median ATE RMSE in m; "lost" = failed runs / runs. As shipped: 5 runs each. Slow: 5 runs on LM-Data, 3 on TUM.

| Sequence | Paper LC / No LC / VOOM | ORB-SLAM2 LC | No LC | VOOM | No LC slow | VOOM slow |
|---|---|---|---|---|---|---|
| fr2 desk | 0.0087 / 0.0114 / 0.0080 | 0.0097 | 0.0118 | 0.0107 | 0.0131 | 0.0121 |
| fr2 person | 0.0065 / 0.0866 / 0.0062 | 0.0064 | 0.0063 | 0.0065 | 0.0063 | 0.0064 |
| fr3 office | 0.0107 / 0.0113 / 0.0100 | 0.0100 | 0.0141 | 0.0112 | 0.0138 | 0.0111 |
| Ground | 0.1658 / 0.1665 / 0.1287 | 0.1721 | 0.1794 | 0.1577 (1/5 lost) | 0.1928 | 0.1641 |
| Walk Head | 0.0135 / 0.0193 / 0.0125 | 0.0245 | 4/5 lost | 0.0213 (2/5 lost) | 0.0175 (1/5 lost) | 0.0152 (2/5 lost) |
| Walk | 0.0213 / 0.0596 / 0.0150 | 0.0210 | 0.0263 (1/5 lost) | 4/5 lost | 0.0270 | 0.0191 |
| MAV | 0.0132 / 0.0195 / 0.0114 | 0.0147 | 5/5 lost | 5/5 lost | 0.0180 | 0.0250 (1/5 lost) |

- Tolerance: max(0.002 m, 25 %). VOOM rows met: fr2 person, fr3 office, Ground as shipped; fr2 person, fr3 office, Walk Head slow.
- Ordering VOOM < No LC: fails on fr2 person, Walk and MAV as shipped; on fr2 person and MAV slow. With 3 to 5 runs and overlapping spreads,
  small differences (fr2 desk, fr2 person) are not significant. Min and max: `docker/results/`.
- Slow feeding reduces the losses (VOOM on LM-Data: 12 of 20 runs lost as shipped, 3 of 20 slow) but does not remove them.
- Secondary, not judged: on keyframes only, VOOM's slow medians are 0.0102, 0.0060, 0.0093, 0.1512, 0.0128, 0.0146, 0.0167 (table order), closer
  to the paper: 5 of 7 within tolerance, and VOOM is better than No LC on 6 of 7 (4 and 5 of 7 as shipped). By issue #14 the paper scored keyframes, so this
  explains part of the gap. Even on keyframes the full rule is not met, because fr2 desk (0.0102 against a limit of 0.0100 m) is outside.
- Default command, final image: fr3 office, RMSE 0.0103 m, tracked share 1.0, `[demo] RESULT: PASS`.

Not testable: fr1 desk1, fr1 desk2, fr3 teddy (detections not shipped). Tables III and IV were not judged.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/yutongwangBIT__VOOM.git
cd yutongwangBIT__VOOM
docker build -t osrr/yutongwangbit__voom:demo .
docker/fetch_data.sh <data>
docker run --rm --init -v <data>:/data:ro osrr/yutongwangbit__voom:demo
docker/run_all.sh <data> <out>            # 105 runs, about 4 h
METHODS="voom_slow orb_nolc_slow" docker/run_all.sh <data> <out_slow>
python3 docker/summary.py <out>; python3 docker/summary.py <out_slow> slow
```

## Limitations / notes

- Every container had 2 CPUs and 6 GB, on a shared machine (load 0.7 to 6.8). The authors' machine is probably faster, which matters for the
  as-shipped losses. No speed claim is made.
- The viewer was off in all runs. VOOM is compiled with `-march=native`, as upstream; ORB-SLAM2 without it.
- Noise-free LM-Data is an assumption; a different variant would change Table II for all methods.
- Why the paper's No LC reaches 0.0866 m on fr2 person is unknown; our 8 No LC runs lie between 0.0057 and 0.0069 m.

## Reviewer note (2026-12-28)

Errors and tracked frames were recomputed from the trajectories with separate code for all 105 as-shipped runs and for 49 of the 58 slow-fed runs, and agree. The other 9 (ORB-SLAM2 without loop closing on TUM, slow, with stretched time stamps) were not recomputed; they do not decide the label. As shipped, tracking on Walk and MAV is always lost at the same frame (734 and 936), for the baseline too, so these are hard spots of the sequences and not random failures.

## Test of this branch

2026-12-29, on a second computer (2 CPU cores, shared, load 2 to 8), upstream at c8a9b1b (current `main`), same patches.
The scripts changed only in what they print: each criterion, the keyframe rules (secondary) and the final RESULT.

- Default command (fr3 office): RMSE 0.0103 m on all frames, 0.0099 m on keyframes, all frames tracked, `RESULT: PASS`. This criterion only asks
  that the run ends normally, tracks 95 % of the frames and can be compared; it does not judge the RMSE against the paper.
- As shipped, all 7 sequences, VOOM and No LC, 3 runs each: 3 of 7 rows within tolerance (fr2 person, fr3 office, Ground), ordering 4 of 7
  (the three TUM sequences and Ground), `RESULT: FAIL`. VOOM lost tracking on 2 of 3 runs on Walk (frame 734), 3 of 3 on Walk Head, 3 of 3 on MAV
  (frame 936). fr2 person: VOOM 0.0067 m, No LC 0.0068 m.
- Slow-fed, the 4 LM-Data sequences, 3 runs each: no run lost. VOOM / No LC medians: Ground 0.1710 / 0.1733, Walk Head 0.0136 / 0.0124, Walk 0.0162 / 0.0410,
  MAV 0.0187 / 0.0178 m; 2 of 4 rows within tolerance (Walk Head, Walk), on keyframes the same 2 of 4. TUM was not repeated slow-fed.
- `ate.py` against evo 1.38.3 (`evo_ape tum -a`) on the keyframes of 18 TUM runs: they differ by at most 0.0001 m.
- No LC on fr2 person with another camera file, one run each: 0.0718 m with `TUM1.yaml`, 0.0714 m with `TUM3.yaml`; fed as fast as possible
  with `TUM2.yaml`: 0.0062 m. So a wrong camera file gives an error of the size in the paper (0.0866 m), but this does not show what happened there.
- Reset: with 3 frames of fr3 office followed by frames from another place, VOOM prints `Track lost soon after initialisation, reseting...` and
  hangs (stopped after 90 s). `Tracking::Reset` calls `LoopClosing::RequestReset`, which waits for the loop-closing thread that is not started.
  With that call commented out it resets and finishes; ORB-SLAM2 with loop closing finishes too.
