# G1 Insulation: a humanoid robot that insulates prefab timber walls

> **Earlier version (28 November 2026).** This describes the simulation, game-controller twin and measurement pipeline built before the final toolkit.
> Its status notes and results table are from that date. For the current state see [PROJECT.md](PROJECT.md) and the [main README](../README.md).

Code, simulation and documentation from our team at the **CTRL Construction Robotics Hackathon** (RWTH Aachen, November 2026), for the **OIKOS** challenge (Bien-Zenker, Hanse Haus): get a **Unitree G1 humanoid** to insulate a prefab timber-frame wall at the factory's existing assembly table, **learning the motion from human demonstrations**.

Everything here is meant to be reused: the MuJoCo model of the setup, VR teleoperation with a Meta Quest 3, steering the real robot with a game controller through a digital twin, recording demonstrations, training an ACT policy with LeRobot, and measuring fill quality with an RGB-D camera.

<p align="center"><a href="concept_slide_press.mp4"><img src="concept_slide_press.jpg" width="720" alt="Concept animation: push the batt over the bay, walk round, pull it in, press it flush"></a><br>
<em>Concept animation of the final task: click for the video (<code>docs/concept_slide_press.mp4</code>, made with <code>sim/concept_video.py</code>)</em></p>

## The problem

In the factory a timber-frame wall lies **flat on a table**. Studs divide it into **bays**, and workers fill each bay by hand with **insulation batts** (mineral wool or wood fibre) cut slightly oversize, pressed in so friction holds them, with **no gaps** at the edges and the surface **flush** with the timber. It is repetitive, bent-over work, the fibres irritate skin and lungs, and labour is short. Classic automation struggles with soft, deformable material. A humanoid could work at the **existing table without changing the line**.

**Event setup:** two closed timber elements stacked on a plinth; the top one (bay 121 × 51.8 cm, 11.7 cm deep, rim 81 cm above the floor) is insulated with a brown glass-wool batt cut to the bay size. Robot: Unitree G1 (29 DoF) with Inspire RH56DFQ hands and one RealSense D435i head camera.

<p align="center">
<img src="photos/event_setup_1.jpg" width="32%"> <img src="photos/event_setup_3.jpg" width="32%"> <img src="photos/event_setup_6.jpg" width="32%"><br>
<em>The event setup: G1 on its hoist next to the stacked timber elements, with the glass-wool batt leaning on them. All photos: <a href="photos">docs/photos/</a></em>
</p>

## What we found, and the task we chose

1. **Reach is the main limit** ([sim findings](SIMULATION.md#findings)). Standing at the long side with arms only, the G1's palms reach just **~18 cm into the 51.8 cm bay**. A full batt can't be placed and pressed from one spot.
2. **The hands did not respond** on the event robot ([details](ROBOT.md#3-hands)), so the task uses the **palms only**: push and press, no grasping.
3. **VR teleop was not reliable enough** for us on the real robot (hand-tracking dropouts), so we recorded the real demos with a **game controller steering a digital twin**, which also gives collision checks and table rules.

The final task, one trial = two recorded phases ([demo script](DEMO_SCRIPT.md)):

| Phase | Robot | Recorded |
|---|---|---|
| `slide_in` | stands behind a flat surface on the bay's far side, pushes the batt with both palms so it slides part-way over the bay | yes |
| walk | walks round to the bay's near side (Unitree's walking controller, D-pad) | no |
| `seat_press` | palms on the batt, pulls it in so it drops into the bay, presses it flush: middle, left, right | yes |

## Pipeline

```
 how demos are made                     what they become                        how runs are judged
 ───────────────────                    ────────────────                        ───────────────────
 game controller ─► digital twin ─┐
   (real robot, docs/GAMEPAD_TWIN) │
 Quest 3 ─► xr_teleoperate ───────┼─► episode_XXXX/        ─► LeRobot dataset ─► ACT policy ─► real robot ─► fill_quality/
   (real robot, docs/VR_TELEOP)    │   data.json + colors/      (Hugging Face)    (LeRobot)     or replay       (RGB-D camera:
 Quest 3 ─► MuJoCo sim ───────────┤   30 Hz: head camera,                                       baseline         fill %, edge gaps,
   (sim, docs/VR_TELEOP)           │   arm + hand joints,                                                         flushness)
 scripted sim demos ──────────────┘   commanded joints
   (docs/SIMULATION)
```

All four sources write **the same episode format** (xr_teleoperate's), so conversion, training and evaluation are the same for all of them.

## Repository map

| Path | What it is |
|---|---|
| [`configs/task.yaml`](../configs/task.yaml) | **Every parameter in one file**: paths, robot / hand / camera, task text, Hugging Face IDs, training settings, fill-quality thresholds, the measured scene, and the sim's controller bindings |
| **Simulation & teleop** (`sim/`) | |
| [`sim/insulation_sim.py`](../sim/insulation_sim.py) | MuJoCo scene: G1 + Inspire (or Dex3) hands at the measured mock-up, soft FEM glass-wool batt, scripted two-palm presses, top-down RGB-D camera |
| [`sim/reach_check.py`](../sim/reach_check.py) | Reach map and sweeps: how much of the bay the palms reach from a standing spot |
| [`sim/scripted_demo.py`](../sim/scripted_demo.py) | Headless scripted press demos, recorded as episodes (no headset needed) |
| [`sim/teleop_sim.py`](../sim/teleop_sim.py) | Quest 3 teleop of the simulated G1 (controllers or hand tracking), records episodes |
| [`sim/controller_control.py`](../sim/controller_control.py) | Quest 3 controller scheme (sticks / buttons to arm IK targets); no viewer or DDS dependency |
| [`sim/digital_twin.py`](../sim/digital_twin.py) | Live twin of the real G1: mirrors it, lets you steer the real arms safely, walks, records, replays |
| [`sim/gamepad.py`](../sim/gamepad.py), [`sim/gamepad_arms.py`](../sim/gamepad_arms.py) | Game controller reader (Xbox / PlayStation) and two-palm IK control with table rules |
| [`sim/concept_video.py`](../sim/concept_video.py) | Concept animation of the task |
| **Pipeline scripts** (`scripts/`, all read `configs/task.yaml`) | |
| [`scripts/record_demos.sh`](../scripts/record_demos.sh) | Real robot: game controller + twin, recording on |
| [`scripts/teleop_record.sh`](../scripts/teleop_record.sh) / [`teleop_record_sim.sh`](../scripts/teleop_record_sim.sh) | Quest 3 teleop + recording, real robot / sim |
| [`scripts/scripted_record_sim.sh`](../scripts/scripted_record_sim.sh) | Scripted sim demos |
| [`scripts/convert_and_push.sh`](../scripts/convert_and_push.sh) / [`convert_and_push_sim.sh`](../scripts/convert_and_push_sim.sh) | Episodes to LeRobot dataset (+ push to Hugging Face), with guards against upstream's silent deletes and merges |
| [`scripts/train_act.sh`](../scripts/train_act.sh), [`bender_train.sbatch`](../scripts/bender_train.sbatch), [`setup_training_pc.sh`](../scripts/setup_training_pc.sh) | Training (local / Slurm) and training-env install |
| [`scripts/eval_offline.sh`](../scripts/eval_offline.sh) / [`eval_real.sh`](../scripts/eval_real.sh) | Policy vs. recorded episode (never moves the robot) / real robot, policy or replay (needs `--i-am-supervising`) |
| [`scripts/setup_network.sh`](../scripts/setup_network.sh), [`robot_services.sh`](../scripts/robot_services.sh) | Laptop static IP for the robot LAN; start / stop / check the services on the robot's PC2 |
| [`scripts/cfg.py`](../scripts/cfg.py), [`common.sh`](../scripts/common.sh) | Config reader and shared shell helpers (`DRY_RUN=1` prints commands without running them) |
| **Measurement** | |
| [`fill_quality/`](../fill_quality/README.md) | Bay calibration, fill %, edge gaps (mm), flushness (mm), success flag, per-method summary table |
| [`results/runs.csv`](../results/runs.csv) | One row per scored trial |
| **Robot & upstream** | |
| [`robot/teleimager_server.yaml`](../robot/teleimager_server.yaml) | Head-camera server config for the robot's PC2 |
| [`patches/`](../patches) | Two small patches to Unitree code: tracking guard for xr_teleoperate, single-head-camera robot type for unitree_lerobot |
| **Docs** | |
| [`docs/SETUP.md`](SETUP.md) | Install everything from scratch (conda envs, Unitree repos, patches) |
| [`docs/SIMULATION.md`](SIMULATION.md) | The MuJoCo sim: scene, commands, scripted demos, findings |
| [`docs/VR_TELEOP.md`](VR_TELEOP.md) | Meta Quest 3: certificates, network, sim teleop with controllers, real teleop with hand tracking |
| [`docs/GAMEPAD_TWIN.md`](GAMEPAD_TWIN.md) | Game controller + digital twin on the real robot: modes, controls, recording, replay, safety |
| [`docs/DEMO_SCRIPT.md`](DEMO_SCRIPT.md) | Step-by-step protocol for recording the slide-in + seat-press demos |
| [`docs/ROBOT.md`](ROBOT.md) | The real G1: network, PC2 services, hands, camera, known problems |
| [`docs/TRAINING.md`](TRAINING.md) | Training on a desktop GPU or a Slurm cluster, checkpoints back to the laptop |
| [`docs/one_pager.md`](one_pager.md) | One-page summary for the jury |
| [`docs/photos/`](photos) | Photos of the event setup (robot, timber elements, batt) |

## Quick start

**1. Install** (details: [docs/SETUP.md](SETUP.md))

```bash
cd ~/Documents
git clone git@github.com:LShivaRudra/g1-insulate-wall.git g1-insulation
# + xr_teleoperate, unitree_lerobot, unitree_sdk2_python, unitree_ros (sparse), the two patches,
#   conda envs tv / unitree_lerobot / realsense-capture: see docs/SETUP.md
```

**2. Try the simulation** (no robot, no headset)

```bash
conda activate tv && cd ~/Documents/g1-insulation
python sim/insulation_sim.py --rigid-batt         # G1 pressing a batt into the bay
python sim/reach_check.py                         # how far into the bay it reaches
```

**3. Record demonstrations**, pick one:

```bash
scripts/record_demos.sh 0.30                      # REAL robot, game controller + twin   (docs/GAMEPAD_TWIN.md, docs/DEMO_SCRIPT.md)
scripts/teleop_record.sh                          # REAL robot, Quest 3 hand tracking     (docs/VR_TELEOP.md section 3)
scripts/teleop_record_sim.sh                      # SIM, Quest 3 controllers              (docs/VR_TELEOP.md section 2)
scripts/scripted_record_sim.sh --episodes 20      # SIM, scripted, no headset             (docs/SIMULATION.md)
```

**4. Convert, train, evaluate, score**

```bash
conda activate unitree_lerobot
scripts/convert_and_push.sh --no-push             # episodes -> LeRobot dataset (drop --no-push to upload)
scripts/train_act.sh                              # ACT, settings from configs/task.yaml (docs/TRAINING.md)
scripts/eval_offline.sh outputs/train/<job>       # policy vs. a recorded episode, plot in results/offline_eval/
scripts/eval_real.sh --i-am-supervising policy outputs/train/<job>   # REAL robot
scripts/eval_real.sh --i-am-supervising replay 0                     # REAL robot, open-loop replay baseline

conda activate realsense-capture
python fill_quality/calibrate_bay.py --live --bay-width-mm 1210 --bay-length-mm 518   # once per camera pose, bay empty
python fill_quality/measure.py --live --method policy                                 # after every trial
python fill_quality/summarise.py --out results/summary.md
```

Every script reads `configs/task.yaml`; any `--key=value` you add on the command line wins. `DRY_RUN=1 scripts/<name>.sh` prints the full command without running it.

## Results

*To be filled in after the evaluation runs (`python fill_quality/summarise.py`).*

| Method | Runs | Success | Fill % | Max gap (mm) | Flush (mm) |
|---|---|---|---|---|---|
| ACT policy | – | – | – | – | – |
| Open-loop replay (baseline) | – | – | – | – | – |
| Human (reference) | – | – | – | – | – |

A run counts as a success when fill ≥ 95 %, the largest edge gap is ≤ 10 mm and the mean flushness is within ±15 mm (`fill_quality.success` in `configs/task.yaml`).

## What is tested and what is not

| Part | Status |
|---|---|
| MuJoCo scene, reach study, scripted presses, top-down RGB-D frames scored by `fill_quality/` | tested |
| Scripted sim demos and fake-operator sim teleop → convert → ACT training (short runs) | tested |
| Fill-quality scorer on synthetic frames (good bay passes, 40 mm gap measured as 41 mm, sunken batt −25 mm) | tested |
| ACT training + offline eval on Unitree's public G1 dataset (laptop: 0.35 s/step at batch 4; inference ~29 it/s) | tested |
| Real robot: network, camera server, hand-service state, digital-twin mirror (0.00 rad difference) | tested, nothing moved |
| Real robot: ~3 min of Quest hand-tracking teleop (arms followed), then the tracking-loss bug that the patch now guards | tested |
| Digital twin live / stop / fault / stale-state / walking / recording / replay | tested against a fake robot on a separate DDS domain |
| Inspire fingers moving on the real robot | **not working** (see [ROBOT.md](ROBOT.md#3-hands)) |
| Quest grasping physics in the sim | not tested |

## Safety

- Nothing in this repo moves the real robot unless you ask for it explicitly: `--send-real` + typing `live` in the twin, `--i-am-supervising` for evaluation, `r` in xr_teleoperate.
- Always have someone at the e-stop, keep the hoist cable clear, and keep hands away from the robot's hands the first time a hand driver starts.
- Glass and stone wool irritate skin and lungs: gloves, long sleeves, mask, glasses. Keep fibres out of the robot's hand joints and wipe the camera lens between runs.

## Built on

[xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate), [unitree_lerobot](https://github.com/unitreerobotics/unitree_lerobot), [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) and [unitree_ros](https://github.com/unitreerobotics/unitree_ros) by Unitree Robotics; [LeRobot](https://github.com/huggingface/lerobot) by Hugging Face; [MuJoCo](https://github.com/google-deepmind/mujoco). Thanks to OIKOS / Bien-Zenker / Hanse Haus and the CTRL hackathon organisers.
