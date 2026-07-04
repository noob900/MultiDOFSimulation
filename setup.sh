#!/usr/bin/env bash
# One-shot setup for MultiDOFSimulation on macOS.
# Creates .venv, installs deps, fetches the Kuka submodule, and generates the URDF.
# Idempotent — safe to re-run.

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$REPO_ROOT"

PY_BIN="${PYTHON:-python3.10}"

echo "==> Checking prerequisites"
if ! command -v "$PY_BIN" >/dev/null 2>&1; then
    echo "  Python 3.10 not found. Install with:  brew install python@3.10"
    exit 1
fi
if ! command -v cmake >/dev/null 2>&1; then
    echo "  cmake not found (needed if nlopt falls back to source). Install with:  brew install cmake"
    exit 1
fi

echo "==> Creating .venv (Python 3.10)"
if [ ! -d .venv ]; then
    "$PY_BIN" -m venv .venv
fi
# shellcheck disable=SC1091
source .venv/bin/activate

echo "==> Installing requirements"
python -m pip install --upgrade pip >/dev/null
python -m pip install -r requirements.txt

echo "==> Installing xacro (for URDF generation)"
python -m pip install xacro >/dev/null

echo "==> Fetching Kuka submodule"
git submodule update --init --recursive

KUKA_BASE="$REPO_ROOT/Slicing/robot_models/kuka_experimental"
URDF_OUT="$KUKA_BASE/kuka_kr10_support/urdf/kr10r1100sixx_pybullet.urdf"

if [ ! -f "$URDF_OUT" ]; then
    echo "==> Resolving ROS \$(find ...) refs in xacros"
    for f in \
        "$KUKA_BASE/kuka_kr10_support/urdf/kr10r1100sixx.xacro" \
        "$KUKA_BASE/kuka_kr10_support/urdf/kr10r1100sixx_macro.xacro" \
        "$KUKA_BASE/kuka_resources/urdf/common_materials.xacro"; do
        sed -i.bak \
            -e "s|\$(find kuka_kr10_support)|$KUKA_BASE/kuka_kr10_support|g" \
            -e "s|\$(find kuka_resources)|$KUKA_BASE/kuka_resources|g" \
            "$f"
        rm -f "$f.bak"
    done

    echo "==> Compiling xacro -> URDF"
    xacro "$KUKA_BASE/kuka_kr10_support/urdf/kr10r1100sixx.xacro" -o "$URDF_OUT"

    echo "==> Rewriting package:// URIs to absolute paths"
    sed -i.bak "s|package://kuka_kr10_support|$KUKA_BASE/kuka_kr10_support|g" "$URDF_OUT"
    rm -f "$URDF_OUT.bak"
else
    echo "==> URDF already present ($URDF_OUT) — skipping generation"
fi

echo
echo "Done. Run:  python run.py"
