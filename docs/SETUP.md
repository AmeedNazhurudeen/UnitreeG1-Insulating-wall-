# Setup and workflow

Everything needed to set this project up from scratch and run the whole pipeline: simulation, teleoperation and recording, dataset, training, evaluation and scoring. All task parameters live in [`configs/task.yaml`](../configs/task.yaml); scripts read them from there.

## 0. Machines and roles

| Machine | Used for | Conda envs |
|---|---|---|
| Laptop (Ubuntu 22.04/24.04, NVIDIA GPU) | MuJoCo sim, teleop + recording, offline eval, real-robot eval, scoring | `g1sim`, `tv`, `unitree_lerobot`, `realsense-capture` |
| Training machine (desktop GPU ≥ 16 GB, or Slurm cluster) | ACT / Diffusion training | `unitree_lerobot` |
| Robot PC2 (Jetson Orin NX on the G1, `192.168.123.164`) | Camera image server, Inspire hand driver | `teleimager` (on the robot) |

Hugging Face carries the dataset from the laptop to the training machine; checkpoints come back with `rsync`/`scp`.

## 1. Workspace

All paths below assume `~/Documents`; if you use other locations, change `paths.*` in `configs/task.yaml`.

```bash
cd ~/Documents
git clone <this-repo-url> g1-insulation

# Unitree code (pinned commits we tested)
git clone https://github.com/unitreerobotics/xr_teleoperate.git
(cd xr_teleoperate && git checkout 7e5026e && git submodule update --init --depth 1)       # teleimager v2.0.8
git clone --recurse-submodules https://github.com/unitreerobotics/unitree_lerobot.git
(cd unitree_lerobot && git checkout 41c2805 && git submodule update --init --recursive)      # LeRobot v0.4.1
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
(cd unitree_sdk2_python && git checkout 814556d)                                            # >= 404fe44d required

# G1 + Inspire hand model for the sim (sparse: only the G1 description, ~100 MB)
git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_ros.git unitree_ros_g1
(cd unitree_ros_g1 && git sparse-checkout set robots/g1_description)
```

Conda: any Miniforge/Miniconda install works. On machines without the Anaconda `defaults` channel (e.g. university HPC), always use `-c conda-forge --override-channels`.

## 2. MuJoCo simulation (`g1sim` env)

```bash
conda create -y -n g1sim python=3.10
conda activate g1sim
pip install -r ~/Documents/g1-insulation/sim/requirements.txt
```

The sim needs the two model repos from step 1: `xr_teleoperate` (G1 + Dex3 MJCF, used for the arm IK) and `unitree_ros_g1` (G1 + Inspire DFQ URDF, the event hands).

```bash
cd ~/Documents/g1-insulation
python sim/insulation_sim.py                    # viewer: G1 + Inspire hands, soft wool batt, scripted two-palm presses
python sim/insulation_sim.py --rigid-batt       # real-time (soft batt runs ~4.5x slower than real time)
python sim/insulation_sim.py --diag             # print per-press force on wool vs timber and batt compression
python sim/insulation_sim.py --hand dex3        # Unitree Dex3 hands instead
python sim/insulation_sim.py --headless --snapshot results/sim_frames   # top-down RGB-D frames for fill_quality/
python sim/reach_check.py                       # reach map -> results/reach_map.png
python sim/reach_check.py --sweep               # reach vs. element height and standing distance
python sim/reach_check.py --element-top 0.75    # any scene value can be overridden
```

**Scene** (`configs/task.yaml`, `scene:`; measured at the event): two identical closed timber elements stacked on a plinth. Each is 131 × 61.8 cm outside and 121 × 51.8 cm clear inside, with 5 cm timber, 12.8 cm total height and 11.7 cm inner depth. The lower element's rim is at 68.2 cm. **The top element is insulated; its rim is at 81.0 cm** and its long side faces the robot. The batt is brown glass wool cut to the inner size (121 × 51.8 × 11.7 cm).

**What the sim models:** the pelvis is fixed in the standing pose, with legs and waist held (as Unitree's balance controller does during arm teleop). Arms and hands use joint PD plus gravity compensation, with gains like xr_teleoperate's. The batt is a soft FEM body (`--rigid-batt` for a rigid box). The robot collides with the scene but not with itself.

**Findings so far:**
- **Reach:** from the long side, with arms only, two palms reach about 18 cm into the 51.8 cm bay, and one palm about ±50 cm of the 121 cm length. The far side needs another strategy, such as working from both sides, pushing the batt across, or stepping.
- **Wrist clearance:** pressing closer than about 12 cm to the near edge puts the wrists on the timber.
- **Hands:** the Inspire presses palm-down. The Dex3 can't, because its thumb sticks out of the palm.

**Troubleshooting:**
- Viewer crashes with a GLib/GSettings error: `export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas`.
- Headless rendering: `MUJOCO_GL=egl`.

## 3. Teleoperation (`tv` env, laptop)

Follows the [xr_teleoperate README](https://github.com/unitreerobotics/xr_teleoperate), with the fixes we needed:

```bash
conda create -y -n tv python=3.10 pinocchio=3.1.0 numpy=1.26.4 -c conda-forge   # do not change these pins
conda activate tv
cd ~/Documents/xr_teleoperate/teleop/teleimager
conda install -y -c conda-forge libjpeg-turbo        # PyTurboJPEG needs libjpeg-turbo >= 3 (Ubuntu 24.04 apt has 2.1)
pip install -e . --no-deps
cd ../televuer && pip install -e .
pip install "params-proto<3"                         # vuer 0.0.60 imports params_proto.Proto (removed in 3.x)
cd ../robot_control/dex-retargeting
pip install --no-deps -e .                           # its pin>=2.7 dependency would replace conda's pinocchio
pip install torch==2.3.0 pytransform3d "nlopt<2.8" trimesh anytree lxml
cd ~/Documents/xr_teleoperate && pip install -r requirements.txt
cd ~/Documents/unitree_sdk2_python && pip install -e .
```

**Expected warnings:**
- `pip check` reports "dex-retargeting requires pin". Expected: conda provides pinocchio.
- `teleop_hand_and_arm.py --help` prints Vuer's help instead of the teleop's. Use `--ee=bogus` to see the real argument list.

**Certificates for the headset** (WebXR needs HTTPS):
- PICO / Quest: a self-signed `cert.pem`/`key.pem` in `~/.config/xr_teleoperate/`.
- Apple Vision Pro: a root CA plus a server certificate whose SAN includes the laptop IP `192.168.123.2`. Install `rootCA.pem` on the device.
- The commands are in the xr_teleoperate README ("televuer" section).

**Firewall:** `sudo ufw allow 8012` (the headset connects to the laptop on port 8012).

**Practice in simulation** (no robot needed): start a DDS sim on domain 1 / `lo`, then run `scripts/teleop_record.sh --sim --no-record`. The organisers' MuJoCo or Isaac G1 both work for this.

## 4. Training env (`unitree_lerobot`)

```bash
cd ~/Documents/g1-insulation
bash scripts/setup_training_pc.sh       # no sudo; conda-forge only; clones unitree_lerobot if missing; safe to re-run
conda activate unitree_lerobot
hf auth login                           # token with WRITE access
```

**On the laptop only** (it talks to the robot during eval), also install the SDK:
```bash
pip install --no-deps -e ~/Documents/unitree_sdk2_python
pip install cyclonedds==0.10.2
```
`--no-deps` stops the SDK's `opencv-python` from clashing with `opencv-python-headless`.

Desktop and Slurm (HPC) training are covered in [`training_pc.md`](training_pc.md). A smoke test on Unitree's public dataset is in its section 2.

## 5. Scoring env (`realsense-capture`)

```bash
conda create -y -n realsense-capture python=3.12
conda activate realsense-capture
pip install numpy opencv-python pyrealsense2 pyyaml
```
See [`fill_quality/README.md`](../fill_quality/README.md). The event wool is brown, so `fill_quality.material: brown_glass_wool`. Its HSV range is a first guess; tune it on site.

## 6. Robot bring-up (on site)

**Network:** connect the laptop to the G1 by Ethernet, then:
```bash
ip -br link                                # find the wired interface (ours: enp12s0)
scripts/setup_network.sh enp12s0           # static 192.168.123.2/24, profile "g1-robot"; --revert to undo
```
Set `robot.network_interface` in `configs/task.yaml`.
- PC1 (`.161`, locomotion) answers ping only.
- PC2 (`.164`) is reachable with `ssh unitree@192.168.123.164`.

**Check that robot state arrives (read-only):** subscribe to `rt/lowstate` on DDS domain 0. It arrives at about 1 kHz.

**PC2 status at the event, and what still needs doing:**

| Item | Found | Needed |
|---|---|---|
| Head camera | RealSense D435i, no wrist cameras | — |
| Image server | `~/teleimager` **v1.5.0**, not autostarted. The `cam_config_server.yaml` head camera has `webrtc_codec: v28` (typo) | **teleimager v2.0.8** (the xr_teleoperate submodule is pinned to it; 1.x, 2.0.x and 2.1.x don't interoperate). Fix the codec to `h264` |
| Inspire hands | RH56DFQ-2L/-2R on `/dev/ttyUSB1` and `/dev/ttyUSB2` (FTDI 4-port adapter), both ID 1, 115200 baud, Modbus RTU. Left/right mapping unknown | An Inspire DFX hand service publishing `rt/inspire/cmd` and `rt/inspire/state` (xr_teleoperate `--ee inspire_dfx`). Not installed. Ask the robot provider |
| System clock | Set to 1970 | Set the date, or certificates can fail |

Caution: one hand still stores a "fingers closed" target from an earlier user. Keep the hands clear the first time a driver starts.

## 7. Workflow

```bash
# 1. Practise and check reach in the sim          (conda activate g1sim)
python sim/insulation_sim.py

# 2. Record demonstrations                         (conda activate tv)
scripts/teleop_record.sh                           # r = start teleop, s = start/stop + save episode, q = quit
scripts/teleop_record.sh --no-record               # practice

# 3. Convert to LeRobot format and push to HF      (conda activate unitree_lerobot)
scripts/convert_and_push.sh                        # --no-push to keep it local; refuses to overwrite without --overwrite

# 4. Train (desktop / cluster)
scripts/train_act.sh                               # settings from configs/task.yaml; any --key=value overrides
POLICY=diffusion scripts/train_act.sh              # second model
sbatch scripts/bender_train.sbatch                 # Slurm

# 5. Evaluate
scripts/eval_offline.sh outputs/train/<job>        # replays a recorded episode through the policy; never moves the robot
scripts/eval_real.sh --i-am-supervising policy outputs/train/<job>   # REAL ROBOT
scripts/eval_real.sh --i-am-supervising replay 0                     # open-loop replay baseline, REAL ROBOT

# 6. Score every trial                              (conda activate realsense-capture)
python fill_quality/calibrate_bay.py --live --bay-width-mm 1210 --bay-length-mm 518   # once per camera pose, bay empty
python fill_quality/measure.py --live --method policy                                 # policy | replay | human
python fill_quality/summarise.py --out results/summary.md
```

Demonstration protocol: see the main [README](../README.md#demonstration-protocol).

## 8. Safety rules

- Nothing commands the real robot unless someone is supervising it. `eval_real.sh` refuses to run without `--i-am-supervising`, and the upstream `eval_g1.py` and `replay_robot.py` have no dry-run switch.
- Don't change the pinned versions in `tv` (`python=3.10`, `pinocchio=3.1.0`, `numpy=1.26.4`), and install teleimager only with `--no-deps`.
- Only `scripts/setup_network.sh` (and `ufw allow 8012`) touches network settings.
- Keep task parameters in `configs/task.yaml`, not in scripts.
- Upstream `convert_unitree_json_to_lerobot.py` deletes `~/.cache/huggingface/lerobot/<repo_id>` and converts every task folder under the raw dir. `convert_and_push.sh` guards against both.
