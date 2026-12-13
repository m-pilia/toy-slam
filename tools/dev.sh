#!/usr/bin/env bash
# Runs a command in the build container, in /work (= repo root).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
containerfile="${repo_root}/container/Containerfile"
# The tag follows the content of container/, so editing it rebuilds the image.
image="toy_slam_build:$(cat "${repo_root}"/container/* | sha256sum | cut -c1-12)"
cache_dir="${HOME}/.cache/toy_slam_build"

if ! docker image inspect "${image}" > /dev/null 2>&1; then
    docker build -t "${image}" -f "${containerfile}" "${repo_root}/container"
fi

mkdir -p "${cache_dir}"
tty_flags=()
if [[ -t 0 && -t 1 ]]; then
    tty_flags=(-it)
fi

exec docker run --rm "${tty_flags[@]}" \
    --user "$(id -u):$(id -g)" \
    -v "${repo_root}:/work" \
    -v "${cache_dir}:/cache" \
    -w /work \
    "${image}" "$@"
