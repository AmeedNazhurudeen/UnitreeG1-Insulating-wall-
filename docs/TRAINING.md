# Training

Two ways to train: a desktop GPU (section 1-5) or a Slurm cluster (the "Bender" section at the end). Both use `scripts/train_act.sh`, which reads every setting from `configs/task.yaml` (`dataset.*`, `train.*`).

| GPU | ACT batch size that fits (measured on Unitree's 4-camera smoke-test dataset; our 1-camera data needs less) | Notes |
|---|---|---|
| RTX 4060 Laptop, 8 GB | 4 (batch 8 runs out of memory) | 0.35 s/step, so 100k steps take ~10 h: use it only for smoke tests |
| RTX 4080 SUPER, 16 GB | 8 | the default in `configs/task.yaml` |
| A40 48 GB / A100 80 GB (cluster) | 32 or more | pass `--batch_size=32` |

# Training on a desktop GPU (example: RTX 4080 SUPER, 16 GB)

The laptop (RTX 4060, 8 GB) runs out of GPU memory training ACT at batch size 8, so all real training runs on the desktop. The laptop records and evaluates; Hugging Face carries the data between the two machines.

```
laptop (event)  ── record ──► convert_and_push.sh ──► HF dataset ──► desktop: train ──► checkpoint ──► laptop: eval / robot
```

## 1. One-time setup on the desktop (~20 min)

```bash
# a) get our repo onto the desktop: same path as on the laptop, so configs/task.yaml works unchanged
#    either copy it from the laptop:
rsync -av --exclude outputs ~/Documents/g1-insulation/ <user>@<desktop>:~/Documents/g1-insulation/
#    or, once it's on GitHub:  git clone <repo-url> ~/Documents/g1-insulation

# b) on the desktop: install the training env (clones unitree_lerobot to ~/Documents/unitree_lerobot)
cd ~/Documents/g1-insulation
bash scripts/setup_training_pc.sh

# c) log in to Hugging Face (token with WRITE access: https://huggingface.co/settings/tokens)
conda activate unitree_lerobot
hf auth login
hf auth whoami
```
The robot SDK (`unitree_sdk2_python`) is **not** needed on the desktop, because it never talks to the robot.

## 2. Smoke test (~15 min, mostly the 11 GB dataset download)

```bash
conda activate unitree_lerobot
cd ~/Documents/g1-insulation
scripts/train_act.sh --repo-id unitreerobotics/G1_Dex3_ToastedBread_Dataset \
  --steps=200 --output_dir=/tmp/act_smoke --job_name=act_smoke --log_freq=20
```
Pass: the log shows `step:200`, `/tmp/act_smoke/checkpoints/` exists, and `nvidia-smi` shows peak memory well below 16 GB. Note the `updt_s` value (seconds per step) so you can estimate the real run.

**Laptop reference (RTX 4060, 8 GB), measured 26 Nov:** batch 8 → out of memory. Batch 4 → 0.35 s/step and a 5.1 GB peak, with loss going from 31 to 4.7 over 200 steps. At that speed, 100k steps would take about 10 h on the laptop. The 4080 SUPER should manage batch 8 in a similar or shorter time per step, i.e. roughly 4–8 h for 50k–100k steps. Check this with its own `updt_s`.

## 3. Real training (Day 1 evening, once the dataset is on HF)

Run inside `tmux` so it survives SSH disconnects:
```bash
tmux new -s train
conda activate unitree_lerobot && cd ~/Documents/g1-insulation
scripts/train_act.sh                                  # ACT, settings from configs/task.yaml (dataset.hf_repo_id, train.*)
# detach: Ctrl-b d      re-attach: tmux attach -t train
```
- Any `--key=value` overrides the config, e.g. `scripts/train_act.sh --steps=50000 --batch_size=16`.
- **Diffusion** as a second model: `POLICY=diffusion scripts/train_act.sh`. Run it after ACT, or in a second tmux window if `nvidia-smi` shows room.
- Checkpoints go to `outputs/train/<job>/checkpoints/<step>/pretrained_model/` (every `train.save_freq` steps, plus `last`).
- **Resume** after a crash or reboot:
  ```bash
  cd ~/Documents/unitree_lerobot/unitree_lerobot/lerobot
  python src/lerobot/scripts/lerobot_train.py --resume=true \
    --config_path=$HOME/Documents/g1-insulation/outputs/train/<job>/checkpoints/last/pretrained_model/train_config.json
  ```
- **Monitor:** the loss in the tmux window; `watch -n5 nvidia-smi`. Optional live curves: `wandb login`, then add `--wandb.enable=true`.
- Out of memory: lower `--batch_size`, or set `PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True`.

## 4. Get the checkpoint back to the laptop

Use either option:
```bash
# a) via Hugging Face (works from anywhere): on the desktop
hf upload slolla1/act_insulate_bay outputs/train/<job>/checkpoints/last/pretrained_model . --private
#    then on the laptop
hf download slolla1/act_insulate_bay --local-dir ~/Documents/g1-insulation/outputs/train/<job>/checkpoints/last/pretrained_model

# b) direct copy (same network / SSH): on the laptop
rsync -av <user>@<desktop>:~/Documents/g1-insulation/outputs/train/<job>/ ~/Documents/g1-insulation/outputs/train/<job>/
```
Then on the laptop: `scripts/eval_offline.sh outputs/train/<job>`. Run `eval_real.sh` only with supervision.

## 5. Training from the event while the desktop is at home

The desktop must be on, with something like Tailscale or another VPN so you can SSH in from the venue. The dataset reaches it through HF and the checkpoint comes back through HF (option 4a), so no direct file transfer is needed. Check that SSH works **before** leaving for the event.

## Notes
- Disk: about 11 GB per public dataset in `~/.cache/huggingface/lerobot/`. Our dataset (about 50 episodes × 4 cameras) should be a few GB.
- Driver 580 / CUDA 13.0 is fine: the pip PyTorch wheel brings its own CUDA runtime.
- Keep `configs/task.yaml` the same on both machines. In particular, `dataset.hf_repo_id` is what the desktop trains on.

---

# Training on Bender (Uni Bonn HPC)

Source: wiki.hpc.uni-bonn.de (gaining_access, running_jobs, storing_and_transfering_data, conda, using_and_installing_software), read 26 Nov 2026.

| | |
|---|---|
| GPUs | 4 nodes × 4 **A40 48 GB**, plus 2 nodes × 8 **A100 80 GB**. Rocky Linux 8, Slurm. |
| Login | `ssh <uni-id>@bender.hpc.uni-bonn.de` with your Uni-ID password. **Only from the Uni Bonn network or VPN**, so at RWTH you need the Uni Bonn VPN. Optional key: `ssh-copy-id <uni-id>@bender.hpc.uni-bonn.de`. |
| Partitions | `A40devel` / `A100devel` 1 h · `A40short` / `A100short` 8 h · `A40medium` / `A100medium` 1 day (max 1 running job per user). GPUs are requested with `--gpus=N`; no `--account` needed. |
| Interactive | `srun --pty --partition=A40devel --gpus=1 --time=1:00:00 /bin/bash` |
| Storage | Home has a **100 GB quota** (check with `quota -s`); conda envs and HF caches count towards it. Per-job fast SSD: `/local/nvme/${USER}_${SLURM_JOB_ID}`. |
| Software | No sudo, apt or yum. Anaconda/Miniconda (`defaults` channel) is **not allowed**; use `module load Miniforge3` (conda-forge). No Docker. The wiki only lists Apptainer for Marvin. |
| Rules | **Never compute on the login node.** Install packages and run anything heavy inside a job. |
| GUI | No sim viewing (no X11 or remote desktop documented for Bender). Use it for training only. |

## One-time setup
```bash
ssh <uni-id>@bender.hpc.uni-bonn.de
module load Miniforge3 && conda init bash && exit        # log in again afterwards
# copy our repo from the laptop (run on the laptop):
rsync -av --exclude outputs ~/Documents/g1-insulation/ <uni-id>@bender.hpc.uni-bonn.de:~/Documents/g1-insulation/
# on Bender, do the install inside a GPU job so conda/pip see the GPU:
srun --pty --partition=A40devel --gpus=1 --time=1:00:00 --cpus-per-task=8 /bin/bash
bash ~/Documents/g1-insulation/scripts/setup_training_pc.sh
conda activate unitree_lerobot && hf auth login
```

## Train
```bash
cd ~/Documents/g1-insulation
sbatch scripts/bender_train.sbatch                    # ACT, A40, 8 h, settings from configs/task.yaml
POLICY=diffusion sbatch scripts/bender_train.sbatch   # Diffusion
squeue --me ; tail -f logs/train_<jobid>.out
```
Smoke test and other examples are in the header of `scripts/bender_train.sbatch`. On a 48 GB A40, try `--batch_size=32` via `EXTRA`.

## Unknown until you try
- **Do compute nodes have internet access** (needed for HF and pip)? Test inside a job with `curl -sI https://huggingface.co | head -1`. If there's no access, download the dataset on the login node before submitting (a short download is fine there): `hf download <repo_id> --repo-type dataset --local-dir ~/.cache/huggingface/lerobot/<repo_id>`.
- CUDA driver version: run `nvidia-smi` inside a job. The pip PyTorch wheel ships its own CUDA runtime but needs a recent enough driver.
- Ask bender-support@hpc.uni-bonn.de if anything is blocked.
