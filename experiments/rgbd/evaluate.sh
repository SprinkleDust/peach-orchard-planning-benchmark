#!/usr/bin/env bash
# Recompute the translation APE from the already synchronized TUM inputs.
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")/../.." && pwd)
destination=${1:-"$root/output/rgbd"}
mkdir -p -- "$destination"
cp "$root"/results/rgbd/*.tum "$destination/"
cd "$destination"
for name in FAST-LIO LeGO-LOAM; do
    evo_ape tum RGB-D-reference.tum "$name.tum" --align --pose_relation trans_part \
        --t_max_diff 0.000001 --no_warnings --save_results "$name-ape.zip" </dev/null
done
python3 "$root/experiments/rgbd/plot_overlay.py" .
