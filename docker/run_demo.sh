#!/bin/bash
# Headless Joint-VO-SF demo.
#  1) all 6 bundled image pairs (data/*): scene flow + static/dynamic segmentation -> /out/pairs/<name>/
#  2) with --tum [seq]: TUM RGB-D sequence (default rgbd_dataset_freiburg3_walking_xyz) from /data/tum
#     (downloaded there if missing, ~530 MB), trajectory + TUM ATE / RPE(1 s) evaluation -> /out/tum/
# Env: MAX_FRAMES (0 = all), VIZ_FRAME (frame index whose scene flow is saved as PNG, default 300)
set -u
OUT=${OUT:-/out}; mkdir -p "$OUT/pairs"
SRC=/opt/jvosf; TOOLS=$SRC/docker/tum_tools
export DISPLAY=:99
Xvfb :99 -screen 0 1280x1024x24 >/dev/null 2>&1 & XPID=$!
sleep 2
fail=0
for d in "$SRC"/data/*/; do
  name=$(basename "$d"); o="$OUT/pairs/${name// /_}"; mkdir -p "$o"
  echo "=== image pair: $name"
  if VO-SF-ImagePair-Headless "$d" "$o/" > "$o/log.txt" 2>&1; then grep '^\[pair\]' "$o/log.txt"; else echo "[demo] pair $name FAILED"; tail -5 "$o/log.txt"; fail=1; fi
done
if [ "${1:-}" = "--tum" ]; then
  SEQ=${2:-rgbd_dataset_freiburg3_walking_xyz}
  TUM=/data/tum; mkdir -p "$TUM" "$OUT/tum"
  if [ ! -f "$TUM/$SEQ/groundtruth.txt" ]; then
    fr=$(echo "$SEQ" | sed -E 's/rgbd_dataset_(freiburg[0-9]).*/\1/')
    echo "[demo] downloading $SEQ ..."
    curl -sL "https://cvg.cit.tum.de/rgbd/dataset/$fr/$SEQ.tgz" | tar -xz -C "$TUM" || { echo "[demo] download failed"; fail=1; }
  fi
  T="$OUT/tum/${SEQ}_jvosf.txt"
  echo "=== TUM $SEQ"
  VO-SF-TUM "$TUM/$SEQ" "$T" "${MAX_FRAMES:-0}" "${VIZ_FRAME:-300}" "$OUT/tum/${SEQ}_sceneflow.png" > "$OUT/tum/${SEQ}_run.log" 2>&1 || fail=1
  grep '^\[tum\]' "$OUT/tum/${SEQ}_run.log"
  GT="$TUM/$SEQ/groundtruth.txt"
  ATE=$(python2 $TOOLS/evaluate_ate.py "$GT" "$T" --plot "$OUT/tum/${SEQ}_ate.png" 2>&1)
  echo "[tum] ATE rmse (m): $ATE"
  python2 $TOOLS/evaluate_rpe.py "$GT" "$T" --fixed_delta --delta 1 --delta_unit s --verbose > "$OUT/tum/${SEQ}_rpe.txt" 2>&1
  echo "[tum] RPE (delta 1 s, i.e. drift per second):"; grep -E "compared|rmse" "$OUT/tum/${SEQ}_rpe.txt"
  U=$(python2 $TOOLS/evaluate_ate.py "$GT" "$T.upstream_format.txt" 2>&1)
  echo "[tum] (ATE of the trajectory written with upstream Datasets::writeTrajectoryFile quaternion convention: $U m)"
  python2 -c "import sys; v=float('$ATE'); sys.exit(0 if v==v and v<1.0 else 1)" 2>/dev/null || { echo "[demo] ATE not finite or > 1 m"; fail=1; }
fi
kill $XPID 2>/dev/null
[ $fail = 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $fail
