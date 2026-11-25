#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
out="${1:-outputs/microscope_grasp}"
mkdir -p "$out"
if [[ -e "$out/grasp_check.json" || -e "$out/grip.json" ]]; then
    echo "Choose a new output directory so this run keeps its own evidence." >&2
    exit 2
fi
"${ISAAC_PYTHON:-$HOME/isaacsim-5.1.0/python.sh}" isaacsim_tools/micromani_microscope_check.py --out "$out"
OPENBLAS_NUM_THREADS=1 "${CAD_PYTHON:-$HOME/.venvs/micromani-cad/bin/python}" isaacsim_tools/micromani_grasp_audit.py "$out"
