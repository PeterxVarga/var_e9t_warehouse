#!/usr/bin/env bash
# Build and validate a physical obstacle scenario without a desktop session.
set -euo pipefail

usage() {
    echo 'Usage: bash scripts/run_autonomous_demo.sh [mid_edge|detour|normal|unreachable|scan_loss|recovery_scan_loss]'
    echo 'Requires Linux, Podman, Git, and enough memory/disk for ROS 2 / Gazebo.'
}
if [[ ${1:-} == --help ]]; then usage; exit 0; fi
if (( $# > 1 )); then usage >&2; exit 2; fi
scenario=${1:-mid_edge}
case "$scenario" in
    mid_edge|detour|normal|unreachable|scan_loss|recovery_scan_loss) ;;
    *) usage >&2; exit 2 ;;
esac
for cmd in podman git; do
    command -v "$cmd" >/dev/null || { echo "Missing command: $cmd" >&2; exit 2; }
done
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
image=localhost/var-e9t-warehouse:repro
podman_cmd=(podman)
# Some rootless server sessions lack a user systemd instance.
case "${PODMAN_CGROUP_MANAGER:-}" in
    '') ;;
    systemd|cgroupfs) podman_cmd+=(--cgroup-manager="$PODMAN_CGROUP_MANAGER") ;;
    *) echo 'Invalid PODMAN_CGROUP_MANAGER' >&2; exit 2 ;;
esac
output="$(mktemp -d "${TMPDIR:-/tmp}/warehouse-autonomy-XXXXXXXX")"
snapshot="$(mktemp -d "${TMPDIR:-/tmp}/warehouse-source-XXXXXXXX")"
trap 'rm -rf -- "$snapshot"' EXIT
echo "Evidence directory: $output"
# Copy only the inputs needed for the run, avoiding stale host build products.
cp -a "$root/src" "$root/scripts" "$root/Containerfile" "$snapshot/"
git -C "$root" rev-parse HEAD > "$output/source-commit.txt"
git -C "$root" status --porcelain > "$output/source-status.txt"
(
    cd "$snapshot"
    find src scripts -type f ! -path '*/__pycache__/*' ! -name '*.pyc' -print0 |
        LC_ALL=C sort -z | xargs -0 sha256sum
    sha256sum Containerfile
) > "$output/source-sha256.txt"
echo "Building $image"
"${podman_cmd[@]}" build --layers -t "$image" -f "$snapshot/Containerfile" "$snapshot" 2>&1 |
    tee "$output/image-build.log"
image_id="$("${podman_cmd[@]}" image inspect "$image" --format '{{.Id}}')"
printf '%s\n' "$image_id" > "$output/image-id.txt"
# Run by image ID to prevent a mutable local tag from changing the run.
"${podman_cmd[@]}" run --rm --network private --ipc private --cpus 5 --memory 4g \
    -e ROS_DOMAIN_ID=173 -e ROS_LOCALHOST_ONLY=1 \
    -e IGN_PARTITION="warehouse_$(basename "$output")" \
    -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2 \
    -v "$snapshot:/source:ro,Z" -v "$output:/evidence:Z" \
    "$image_id" bash -c '
        set -eo pipefail
        cd /workspace
        cp -a /source/src /source/scripts .
        source /opt/ros/humble/setup.bash
        colcon build --packages-up-to warehouse_control
        source install/setup.bash
        timeout --kill-after=20s 900s xvfb-run -a -s "-screen 0 640x480x24 -nolisten tcp" \
            python3 -u scripts/validate_autonomous_obstacles.py \
            --case "$1" --output "/evidence/$1"
    ' bash "$scenario" 2>&1 | tee "$output/validation.log"
test -s "$output/$scenario/result.json"
echo "PASS: $output/$scenario/result.json"
