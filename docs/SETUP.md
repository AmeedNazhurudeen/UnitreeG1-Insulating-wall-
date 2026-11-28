# Setup: install everything from scratch

This page installs every piece of software the project uses. Do the sections you need:

| You want to... | Do sections |
|---|---|
| Run the MuJoCo simulation only | 1, 2 |
| Teleoperate (VR headset or game controller), in the sim or on the real robot | 1, 2, 3 |
| Convert data, train, evaluate | 1, 4 |
| Score fill quality with the RealSense camera | 1, 5 |
| Connect the real robot | 6 ([ROBOT.md](ROBOT.md) has the details) |

All paths below assume everything is cloned into `~/Documents`. If you use other folders, change `paths.*` in [`configs/task.yaml`](../configs/task.yaml): every script and program reads its paths from there.

Tested on: Ubuntu 24.04, NVIDIA RTX 4060 Laptop (driver 595, CUDA 13.2), Miniconda.

## 0. Machines and conda environments

| Machine | Used for | Conda envs |
|---|---|---|
| Laptop (Ubuntu 22.04 / 24.04, NVIDIA GPU) | sim, teleop + recording, digital twin, offline eval, real-robot eval, scoring | `tv`, `unitree_lerobot`, `realsense-capture` |
| Training machine (desktop GPU with 16 GB or more, or a Slurm cluster) | ACT / Diffusion training | `unitree_lerobot` |
| Robot PC2 (Jetson Orin NX inside the G1, `192.168.123.164`) | head-camera server, Inspire hand driver | `teleimager_v2` (on the robot) |

| Env | What runs in it |
|---|---|
| `tv` | everything that talks to a robot or a headset: `xr_teleoperate`, all of `sim/` (MuJoCo is installed into it), the digital twin, the game controller |
| `unitree_lerobot` | converting episodes to a LeRobot dataset, training, offline evaluation, real-robot evaluation |
| `realsense-capture` | fill-quality scoring (`fill_quality/`) with a live RealSense camera |

Hugging Face carries the dataset from the laptop to the training machine; checkpoints come back through Hugging Face or `rsync`.

## 1. Clone this repo and the Unitree code

```bash
cd ~/Documents
git clone git@github.com:LShivaRudra/g1-insulate-wall.git g1-insulation

# Unitree code, at the commits we tested
git clone https://github.com/unitreerobotics/xr_teleoperate.git
(cd xr_teleoperate && git checkout 7e5026e && git submodule update --init --depth 1)     # v1.6, teleimager v2.0.8
git clone --recurse-submodules https://github.com/unitreerobotics/unitree_lerobot.git
(cd unitree_lerobot && git checkout 41c2805 && git submodule update --init --recursive)    # LeRobot v0.4.1
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
(cd unitree_sdk2_python && git checkout 814556d)                                          # needs >= 404fe44d

# G1 + Inspire hand model for the sim (sparse checkout: only the G1 description, ~100 MB)
git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_ros.git unitree_ros_g1
(cd unitree_ros_g1 && git sparse-checkout set robots/g1_description)
```

**Our two local patches to Unitree code** (both small, both in [`patches/`](../patches)):

```bash
# 1. xr_teleoperate: hold the arms when the headset loses tracking (otherwise televuer can send wrist poses ~1e13 m away)
cd ~/Documents/xr_teleoperate && git apply ~/Documents/g1-insulation/patches/xr_teleoperate_tracking_guard.patch

# 2. unitree_lerobot: robot type Unitree_G1_Inspire_HeadCam = G1 + Inspire hands + ONE monocular head camera, no wrist
#    cameras (upstream's Unitree_G1_Inspire expects a stereo head camera + 2 wrist cameras, which the event robot does not have)
cd ~/Documents/unitree_lerobot && git apply ~/Documents/g1-insulation/patches/unitree_lerobot_single_head_camera.patch
```

Check with `git -C <repo> diff --stat` that each patch is applied. Undo with `git apply -R <patch>`.

Conda: any Miniforge / Miniconda works. On machines without the Anaconda `defaults` channel (e.g. university clusters), add `-c conda-forge --override-channels` to every `conda install`.

## 2. MuJoCo simulation

The sim runs in the `tv` env (section 3); it only needs MuJoCo added:

```bash
conda activate tv
pip install mujoco==3.17.0        # changes none of tv's pinned versions
```

Sim only, without teleop? A small separate env is enough:

```bash
conda create -y -n g1sim python=3.10 && conda activate g1sim
pip install -r ~/Documents/g1-insulation/sim/requirements.txt
```
(`sim/teleop_sim.py`, `sim/scripted_demo.py` and `sim/digital_twin.py` also import xr_teleoperate code, so those three need `tv`.)

Test: `cd ~/Documents/g1-insulation && python sim/insulation_sim.py --rigid-batt` opens a viewer with the G1 pressing a batt. More in [SIMULATION.md](SIMULATION.md).

## 3. Teleop env `tv` (laptop)

Follows the [xr_teleoperate README](https://github.com/unitreerobotics/xr_teleoperate), plus the fixes we needed on Ubuntu 24.04:

```bash
conda create -y -n tv python=3.10 pinocchio=3.1.0 numpy=1.26.4 -c conda-forge    # do NOT change these pins
conda activate tv
cd ~/Documents/xr_teleoperate/teleop/teleimager
conda install -y -c conda-forge libjpeg-turbo        # PyTurboJPEG needs libjpeg-turbo >= 3 (Ubuntu 24.04 apt has 2.1)
pip install -e . --no-deps                           # always --no-deps for teleimager
cd ../televuer && pip install -e .
pip install "params-proto<3"                         # vuer 0.0.60 imports params_proto.Proto, removed in 3.x
cd ../robot_control/dex-retargeting
pip install --no-deps -e .                           # its pin>=2.7 dependency would replace conda's pinocchio
pip install torch==2.3.0 pytransform3d "nlopt<2.8" trimesh anytree lxml
cd ~/Documents/xr_teleoperate && pip install -r requirements.txt
cd ~/Documents/unitree_sdk2_python && pip install -e .
pip install mujoco==3.17.0                           # for sim/ (section 2)
```

Check:
```bash
python -c "import pinocchio, numpy; print(pinocchio.__version__, numpy.__version__)"   # 3.1.0 1.26.4
python -c "import teleimager, televuer, unitree_sdk2py, mujoco; print('ok')"
```

**Expected warnings (harmless):**
- `pip check` says "dex-retargeting requires pin": conda provides pinocchio.
- `teleop_hand_and_arm.py --help` prints Vuer's help, not the teleop's (Vuer grabs `--help` on import). `--ee=bogus` shows the real argument list.

**For VR headsets** (not needed for the game controller): an HTTPS certificate and an open port. See [VR_TELEOP.md](VR_TELEOP.md) section 0.

```bash
sudo ufw allow 8012          # the headset connects to the laptop on port 8012
```

**For the game controller:** nothing to install. Plug it in (USB or Bluetooth) and check `ls /dev/input/js*`. If the device is not readable, add yourself to the `input` group (`sudo usermod -aG input $USER`, then log out and in). Details: [GAMEPAD_TWIN.md](GAMEPAD_TWIN.md).

## 4. Training env `unitree_lerobot`

```bash
cd ~/Documents/g1-insulation
bash scripts/setup_training_pc.sh       # no sudo; conda-forge only; clones unitree_lerobot if missing; safe to re-run
conda activate unitree_lerobot
hf auth login                           # Hugging Face token with WRITE access
```

Then apply the `unitree_lerobot` patch from section 1 (the script clones a fresh copy if there was none).

**On the laptop only** (it talks to the robot during evaluation), also install the robot SDK:
```bash
pip install --no-deps -e ~/Documents/unitree_sdk2_python
pip install cyclonedds==0.10.2
```
`--no-deps` stops the SDK's `opencv-python` from clashing with LeRobot's `opencv-python-headless` (both write `cv2/`). `pip check` then warns "requires opencv-python": expected.

Desktop and Slurm (HPC) training, and a smoke test on Unitree's public dataset: [TRAINING.md](TRAINING.md).

## 5. Scoring env `realsense-capture`

```bash
conda create -y -n realsense-capture python=3.12
conda activate realsense-capture
pip install numpy opencv-python pyrealsense2 pyyaml
```

See [`fill_quality/README.md`](../fill_quality/README.md). The event wool is brown, so `fill_quality.material: brown_glass_wool`. Its HSV colour range is a first guess: tune it on site.

## 6. Robot connection (on site)

```bash
ip -br link                                # find the wired interface (ours: enp12s0)
scripts/setup_network.sh enp12s0           # static 192.168.123.2/24, NetworkManager profile "g1-robot"; --revert to undo
ping 192.168.123.164                       # robot PC2
```
Set `robot.network_interface` in `configs/task.yaml` to your interface. Everything else about the robot (PCs, services on PC2, hands, camera, known problems): [ROBOT.md](ROBOT.md).

## 7. Rules we kept

- Nothing commands the real robot unless someone supervises it with the e-stop in reach. `eval_real.sh` refuses to run without `--i-am-supervising`; the twin only sends with `--send-real` and after you type `live`. Upstream `eval_g1.py` and `replay_robot.py` have no dry-run switch: they always move the robot.
- Don't change the pinned versions in `tv` (`python=3.10`, `pinocchio=3.1.0`, `numpy=1.26.4`), and install teleimager only with `--no-deps`.
- Only `scripts/setup_network.sh` (and `ufw allow 8012`) touches network settings.
- Keep task parameters in `configs/task.yaml`, not in scripts.
- Upstream `convert_unitree_json_to_lerobot.py` deletes `~/.cache/huggingface/lerobot/<repo_id>` if it exists, and converts every task folder under the raw-data folder. `scripts/convert_and_push.sh` guards against both.
