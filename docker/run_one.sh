#!/bin/bash
# One SLAM run plus its evaluation. Usage: run_one.sh <voom|voom_slow|orb|orb_nolc|orb_nolc_slow> <sequence> [output dir]
# Sequences: fr2_desk fr2_person fr3_office diamond_walk diamond_ground diamond_head diamond_dji (under $DATA, default /data)
set -uo pipefail
M=$1; Q=$2; D=${DATA:-/data}; V=/opt/voom; O=${3:-$(mktemp -d)}
mkdir -p "$O" && cd "$O" || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
bin=rgbd_tum_with_ellipse; scale=1; offset=0
case $Q in
  fr2_desk)   img=$D/rgbd_dataset_freiburg2_desk/rgbd_dataset_freiburg2_desk; cam=TUM2; as=fr2_desk/fr2_desk.txt; det=fr2_desk/detections_yolov8x_seg_tum_rgbd_fr2_desk_with_ellipse.json ;;
  fr2_person) img=$D/rgbd_dataset_freiburg2_desk_with_person/rgbd_dataset_freiburg2_desk_with_person; cam=TUM2; as=fr2_person/fr2_person_associated.txt; det=fr2_person/detections_yolov8x_seg_fr2_person_with_ellipse.json ;;
  fr3_office) img=$D/rgbd_dataset_freiburg3_long_office_household/rgbd_dataset_freiburg3_long_office_household; cam=TUM3; as=fr3/fr3_office.txt; det=fr3/detections_yolov8x_seg_fr3_office_with_ellipse.json ;;
  diamond_walk)   z=diamond_walk;         as=diamond_walk/diamond_walk_associated.txt; det=diamond_walk/detections_yolov8x_seg_diamond_with_ellipse.json ;;
  diamond_ground) z=diamond_ground_robot; as=diamond_ground/diamond_ground_robot_associated.txt; det=diamond_ground/detections_yolov8x_seg_diamond_ground_robot_with_ellipse.json ;;
  diamond_head)   z=diamond_walk_head;    as=diamond_head/diamond_walk_head_associated.txt; det=diamond_head/detections_yolov8x_seg_diamond_walk_head_with_ellipse.json ;;
  diamond_dji)    z=diamond_dji;          as=diamond_dji/diamond_dji_associated.txt; det=diamond_dji/detections_yolov8x_seg_diamond_dji_with_ellipse.json ;;
  *) echo "unknown sequence $Q"; exit 2 ;;
esac
gt=${img:-}/groundtruth.txt
if [[ $Q == diamond_* ]]; then
  img=$D/$z/$z; gt=$D/$z/$z.gt; cam=diamond_walk
  bin=rgbd_diamond_with_ellipse; scale=10   # the upstream loader multiplies nanoseconds by 1e-10
fi
[ -f "$img/$(awk 'NR==1{print $2}' "$V/Data/$as")" ] || { echo "[demo] images of $Q not found under $D"; echo "[demo] RESULT: FAIL"; exit 1; }
if [ "$M" = voom_slow ]; then export VOOM_FRAME_TIME=0.15; fi
if [[ $M == voom* ]]; then
  "$V/bin/$bin" "$V/Vocabulary/ORBvoc.txt" "$V/Cameras/$cam.yaml" "$img" "$V/Data/$as" "$V/Data/$det" points run > slam.log 2>&1
  rc=$?; mv -f run/*_tum.txt run/map_objects_run.txt . 2>/dev/null; rm -rf run
  all=all_frames_run_tum.txt; kf=keyframes_poses_run_tum.txt; live="--live camera_poses_run_tum.txt"
else
  cp "$V/Data/$as" assoc.txt
  if [ $scale = 10 ]; then awk '{printf "%.6f %s %.6f %s\n",$1*1e-9,$2,$3*1e-9,$4}' "$V/Data/$as" > assoc.txt; scale=1; export ORB_RAY_DEPTH=1; fi
  if [[ $M == orb_nolc* ]]; then export ORB_NO_LC=1; fi
  if [ "$M" = orb_nolc_slow ]; then   # ORB-SLAM2 paces by the timestamps: stretch them to 0.15 s per frame
    k=$(awk 'NR==1{a=$1} {b=$1} END{printf "%.9f", 0.15*(NR-1)/(b-a)}' assoc.txt)
    t0=$(awk 'NR==1{print $1}' assoc.txt)
    awk -v k="$k" -v t="$t0" '{printf "%.6f %s %.6f %s\n",($1-t)*k,$2,($3-t)*k,$4}' assoc.txt > slow.txt
    mv slow.txt assoc.txt; scale=$(awk -v k="$k" 'BEGIN{printf "%.12f",1/k}'); offset=$t0
  fi
  /opt/orbslam2/Examples/RGB-D/rgbd_tum "$V/Vocabulary/ORBvoc.txt" "$V/Cameras/$cam.yaml" "$img" assoc.txt > slam.log 2>&1
  rc=$?; all=CameraTrajectory.txt; kf=KeyFrameTrajectory.txt; live=
fi
echo "[demo] $M $Q exit code $rc, load $(cut -d' ' -f1 /proc/loadavg), $(grep -a 'median tracking' slam.log), loops closed: $(grep -ac 'Loop detected' slam.log)"
# shellcheck disable=SC2086
python3 -I /opt/docker/ate.py --gt "$gt" --all "$all" --kf "$kf" $live --assoc "$V/Data/$as" --time-scale $scale --time-offset $offset --exit-code $rc --out result.json \
  --name "$M $Q"
