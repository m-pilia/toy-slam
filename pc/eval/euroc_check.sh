#!/usr/bin/env bash
# Runs VINS on a EuRoC sequence (ASL format) and evaluates the loop-closed
# keyframe trajectory against the ground truth (ATE, SE3 alignment).
# Run in the build container:
#   tools/dev.sh pc/eval/euroc_check.sh <MH_01_easy dir> [out dir]
set -euo pipefail

dataset="$1"
out="${2:-/cache/runs/$(basename "${dataset}")}"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

cargo build --release --manifest-path "${repo_root}/native/Cargo.toml" -p toy_slam_cli
"${repo_root}/native/target/release/toy_slam_cli" euroc "${dataset}" \
    --config "${repo_root}/native/vins/upstream/config/euroc/euroc_config.yaml" \
    --out "${out}" 2> "${out}.log"

mkdir -p "${out}/eval"
cd "${out}/eval"
# evo writes groundtruth.tum next to the input name.
cp "${dataset}/mav0/state_groundtruth_estimate0/data.csv" groundtruth.csv
evo_traj euroc groundtruth.csv --save_as_tum > /dev/null
# evo reads TUM times in seconds; EuRoC ground truth is converted the same way.
echo "== loop-closed keyframes"
evo_ape tum groundtruth.tum ../trajectory.tum --align --no_warnings | tee ape_loop.txt
echo "== odometry"
evo_ape tum groundtruth.tum ../odometry.tum --align --no_warnings | tee ape_odometry.txt
