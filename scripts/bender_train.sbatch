#!/bin/bash
# Train on the Uni Bonn "Bender" GPU cluster (Slurm). Submit from the login node:
#   cd ~/Documents/g1-insulation && sbatch scripts/bender_train.sbatch
#   POLICY=diffusion sbatch scripts/bender_train.sbatch           # second model
#   # smoke test on Unitree's public dataset (sbatch passes your shell's env vars to the job):
#   EXTRA="--dataset.repo_id=unitreerobotics/G1_Dex3_ToastedBread_Dataset --steps=200 --output_dir=$HOME/act_smoke --job_name=act_smoke" \
#     sbatch --partition=A40devel --time=0:50:00 scripts/bender_train.sbatch
# Watch: squeue --me ; tail -f logs/train_<jobid>.out ; cancel: scancel <jobid>
#
# Partitions (wiki.hpc.uni-bonn.de/running_jobs): A40devel 1h | A40short 8h | A40medium 1 day (1 job/user)
#                                                 A100devel 1h | A100short 8h | A100medium 1 day (1 job/user)
# A40 = 48 GB (plenty for ACT / Diffusion / SmolVLA). Use A100 (80 GB) only for Pi0/Pi0.5/GR00T-size models.
#SBATCH --job-name=g1_train
#SBATCH --partition=A40short
#SBATCH --time=08:00:00
#SBATCH --gpus=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=8
#SBATCH --mem=64G
#SBATCH --output=logs/train_%j.out

set -eo pipefail
echo "job $SLURM_JOB_ID on $(hostname) at $(date)"; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader

module load Miniforge3
source "$(conda info --base)/etc/profile.d/conda.sh"
conda activate unitree_lerobot

export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
export PYTHONNOUSERSITE=1   # never pick up ~/.local pip --user packages
python -c "import torch, sys; print('python', sys.executable, '| torch', torch.__version__, torch.__file__)"
cd "$SLURM_SUBMIT_DIR"
# shellcheck disable=SC2086
scripts/train_act.sh --num_workers=${SLURM_CPUS_PER_TASK:-8} ${EXTRA:-}
echo "done at $(date)"
