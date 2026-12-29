#!/bin/bash
# Download the public sequences (9.3 GB in all). Usage: fetch_data.sh <data dir> [sequence ...]
# LM-Data is for research use only (https://peringlab.org/lmdata/).
set -euo pipefail
D=$1; shift; mkdir -p "$D"; D=$(realpath "$D")
[ $# -gt 0 ] || set -- fr3_office fr2_desk fr2_person diamond_walk diamond_ground_robot diamond_walk_head diamond_dji
T=https://cvg.cit.tum.de/rgbd/dataset; L=https://www.doc.ic.ac.uk/~wl208/lmdata
for q in "$@"; do
  case $q in
    fr3_office) u=$T/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz ;;
    fr2_desk)   u=$T/freiburg2/rgbd_dataset_freiburg2_desk.tgz ;;
    fr2_person) u=$T/freiburg2/rgbd_dataset_freiburg2_desk_with_person.tgz ;;
    diamond_*)  u=$L/$q.zip ;;
    *) echo "unknown sequence $q"; exit 2 ;;
  esac
  f=$(basename "$u"); n=${f%.*}; mkdir -p "$D/$n"
  curl -fL -C - --retry 5 -o "$D/$f" "$u"
  if [ "${f##*.}" = tgz ]; then
    tar xzf "$D/$f" -C "$D/$n" --no-same-owner
  else
    unzip -q "$D/$f" -d "$D/$n"; curl -fL -o "$D/$n/$n.gt" "$L/$n.gt"
    ln -sfn cam0/data "$D/$n/$n/rgb"; ln -sfn depth0/data "$D/$n/$n/depth"
  fi
  rm "$D/$f"
done
