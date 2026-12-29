#!/bin/bash
# All sequences x methods x repetitions, one container at a time. Usage: run_all.sh <data> <out> [repetitions]
# Finished runs are skipped, so it can be restarted. SEQS and METHODS restrict it; IMAGE and NAME set the image and the container name.
set -uo pipefail
DATA=$(realpath "$1"); mkdir -p "$2"; OUT=$(realpath "$2"); N=${3:-5}
for r in $(seq 1 "$N"); do
  for q in ${SEQS:-fr3_office fr2_desk fr2_person diamond_walk diamond_ground diamond_head diamond_dji}; do
    for m in ${METHODS:-voom orb_nolc orb}; do
      o=$OUT/$q/$m/$r
      [ -f "$o/result.json" ] && continue
      mkdir -p "$o"
      timeout -k 20 1500 docker run --rm --init --name "${NAME:-voom_run}" --cpus=2 --memory=6g --memory-swap=6g --network none \
        -e NVIDIA_VISIBLE_DEVICES=void -u "$(id -u):$(id -g)" -v "$DATA":/data:ro -v "$o":/out \
        "${IMAGE:-voom:demo}" bash /opt/docker/run_one.sh "$m" "$q" /out > "$o/run.log" 2>&1
      c=$?
      if [ ! -f "$o/result.json" ]; then docker rm -f "${NAME:-voom_run}" > /dev/null 2>&1; echo "{\"ok\": false, \"exit_code\": $c}" > "$o/result.json"; fi
      echo "$(date '+%F %T') $q $m $r rc=$c load=$(cut -d' ' -f1 /proc/loadavg)" >> "$OUT/progress.log"
    done
  done
done
