#!/usr/bin/env bash
# One-shot setup of the `unitree_lerobot` training env on a Linux + NVIDIA machine.
# Mirrors unitree_lerobot's README install. Safe to re-run (skips what exists).
# NO sudo needed: everything goes into your home directory, conda-forge channel only
# (required on Uni Bonn HPC, where Anaconda/Miniconda "defaults" channels are not allowed).
# Usage: bash scripts/setup_training_pc.sh
#   On Bender: run it inside an interactive GPU job (see docs/training_pc.md), not on the login node.
set -euo pipefail
# Ignore ~/.local (pip --user) packages: they shadow the env's torch/torchcodec and break FFmpeg loading.
export PYTHONNOUSERSITE=1

DOCS="$HOME/Documents"
UL="$DOCS/unitree_lerobot"
ENV=unitree_lerobot
mkdir -p "$DOCS"

# HPC (LMod): use the central Miniforge module if conda isn't on PATH yet
if ! command -v conda >/dev/null && type module >/dev/null 2>&1; then
  module load Miniforge3 || true
fi
command -v conda >/dev/null || {
  echo "conda not found. Install Miniforge into your home (no sudo):"
  echo "  wget https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh"
  echo "  bash Miniforge3-Linux-x86_64.sh -b -p \$HOME/miniforge3 && \$HOME/miniforge3/bin/conda init bash"
  echo "then open a new terminal and re-run this script."; exit 1; }
source "$(conda info --base)/etc/profile.d/conda.sh"
CF=(--override-channels -c conda-forge)
command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,memory.total --format=csv,noheader \
  || echo "NOTE: no GPU visible here (login node?). Install still works; the CUDA check at the end will fail."

# 1. env FIRST (never install into base: on HPC it is a read-only central install)
if ! conda env list | awk '{print $1}' | grep -qx "$ENV"; then
  conda create -y -n "$ENV" "${CF[@]}" python=3.10 git
fi
set +u; conda activate "$ENV"; set -u   # conda activation hooks may use unset vars
[[ "${CONDA_DEFAULT_ENV:-}" == "$ENV" ]] || { echo "ERROR: could not activate $ENV (got '${CONDA_DEFAULT_ENV:-none}')"; exit 1; }
echo "env: $CONDA_PREFIX"
# make the env always ignore ~/.local on activate (takes effect from the next `conda activate`)
conda env config vars set -n "$ENV" PYTHONNOUSERSITE=1 >/dev/null
# Use the env's OWN python by full path (on HPC a bare `python` can resolve to the read-only central Miniforge)
PY="$CONDA_PREFIX/bin/python"
if [[ ! -x "$PY" ]]; then
  echo "env has no python yet -> installing python 3.10 + git into it"
  conda install -y -n "$ENV" "${CF[@]}" python=3.10 git
fi
hash -r
[[ "$("$PY" -c 'import sys; print(sys.prefix)')" == "$CONDA_PREFIX" ]] || { echo "ERROR: $PY is not the env's python"; exit 1; }
echo "python: $PY ($("$PY" --version))"
command -v git >/dev/null || conda install -y -n "$ENV" "${CF[@]}" git

# 2. repo (+ LeRobot submodule, v0.4.1)
if [[ ! -d "$UL/.git" ]]; then
  git clone --recurse-submodules https://github.com/unitreerobotics/unitree_lerobot.git "$UL"
else
  git -C "$UL" submodule update --init --recursive
fi

conda install -y -n "$ENV" "${CF[@]}" pinocchio
conda install -y -n "$ENV" "${CF[@]}" ffmpeg=7.1.1

# 3. LeRobot + unitree_lerobot (editable), everything into the env
"$PY" -m pip install -e "$UL/unitree_lerobot/lerobot"
"$PY" -m pip install -e "$UL"

# 4. checks
"$PY" - <<'EOF'
import torch, lerobot, unitree_lerobot, sys, os
for m in (torch, lerobot):
    assert os.environ["CONDA_PREFIX"] in m.__file__ or "Documents/unitree_lerobot" in m.__file__, \
        f"{m.__name__} loaded from outside the env: {m.__file__}"
from torchcodec.decoders import VideoDecoder   # needs the env's FFmpeg libs
print("torchcodec OK |", end=" ")
print("torch", torch.__version__, "| CUDA available:", torch.cuda.is_available(),
      "|", torch.cuda.get_device_name(0) if torch.cuda.is_available() else "-")
assert torch.cuda.is_available(), "CUDA not available - check driver / torch build"
EOF
ffmpeg -hide_banner -encoders 2>/dev/null | grep -q libsvtav1 && echo "ffmpeg: libsvtav1 OK" || echo "WARNING: ffmpeg has no libsvtav1"
echo
echo "Done. Next:  conda activate $ENV && hf auth login   (token with WRITE access)"
