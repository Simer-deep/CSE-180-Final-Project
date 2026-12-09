#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ $# -ne 1 || ! -f "$1" ]]; then
    echo "Usage: bash scripts/prepare_submission.sh /path/to/yolov8n.pt" >&2
    exit 1
fi

source_model="$(realpath -- "$1")"
mkdir -p "$root/models"
model="$root/models/yolov8n.pt"
if [[ ! "$source_model" -ef "$model" ]]; then
    cp -- "$source_model" "$model"
fi

# Run with the same Python environment used by the detector.
tmp="$(mktemp "$root/.installed_dependencies.XXXXXX")"
trap 'rm -f "$tmp"' EXIT

{
    echo "Warehouse search dependencies"
    echo
    echo "Python interpreter: $(command -v python3)"
    python3 --version
    echo
    echo "Python packages (pip freeze):"
    python3 -m pip freeze
    echo
    echo "Manually installed apt packages (includes course/base packages):"
    if command -v apt-mark >/dev/null 2>&1; then
        apt-mark showmanual
    else
        echo "apt-mark unavailable on this system"
    fi
    echo
    echo "Installed ROS Jazzy apt package versions:"
    if command -v dpkg-query >/dev/null 2>&1; then
        dpkg-query -W -f='${Package}\t${Version}\n' 'ros-jazzy-*' 2>/dev/null || true
    fi
    echo
    echo "Required model: models/yolov8n.pt"
    cd "$root"
    sha256sum models/yolov8n.pt
} > "$tmp"

mv -- "$tmp" "$root/installed_dependencies.txt"
echo "Saved models/yolov8n.pt and installed_dependencies.txt"
