#!/bin/bash
# Headless Pagor KITTI benchmark (paper Sec. V, "hard" split: pairs 10-15 m apart).
# Writes a copy of configs/$CONFIG with dataset_path=$DATA_DIR and a split folder holding only the
# sequences in $SEQS, runs the upstream kitti_bm binary on them (every $DOWNSAMPLE-th pair), then
# summarizes the per-sequence success rates (RE < 5 deg and TE < 2 m, as in kitti_benchmark.cpp).
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

PKG=$(rospack find pagor)
DATA_DIR=${DATA_DIR:-/data}
SEQS=${SEQS:-"00 05 06 07 08"}
read -r -a sequences <<< "$SEQS"
DOWNSAMPLE=${DOWNSAMPLE:-100}
CONFIG=${CONFIG:-pagor.yaml}
MIN_SUCC=${MIN_SUCC:-0.5}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT_DIR"
WORK=$(mktemp -d)

for s in 00 05 06 07 08; do
    for f in calib.txt poses.txt; do
        [ -f "$DATA_DIR/$s/$f" ] || { echo "[demo] missing $DATA_DIR/$s/$f (all five pose files are loaded)"; exit 2; }
    done
done
mkdir -p "$WORK/split"
for s in "${sequences[@]}"; do
    cp "$PKG/data_split/kitti/kitti${s}_10to15.txt" "$WORK/split/"
done
SPLIT_REL=$(realpath --relative-to="$PKG" "$WORK/split")
sed -e "s#^  dataset_path: .*#  dataset_path: \"$DATA_DIR\"#" \
    -e "s#^  split_dir: .*#  split_dir: \"$SPLIT_REL\"#" \
    "$PKG/configs/$CONFIG" > "$WORK/$CONFIG"
CONFIG_REL=$(realpath --relative-to="$PKG/configs" "$WORK/$CONFIG")

echo "[demo] config=$CONFIG seqs=\"$SEQS\" downsample=$DOWNSAMPLE data=$DATA_DIR out=$OUT_DIR"
cd "$PKG"
/catkin_ws/devel/lib/pagor/kitti_bm "$CONFIG_REL" "$DOWNSAMPLE" 2>&1 | tee "$OUT_DIR/kitti_bm.log"
python3 "$PKG/docker/summarize.py" "$OUT_DIR/kitti_bm.log" --min-succ "$MIN_SUCC" --seqs "${sequences[@]}"
