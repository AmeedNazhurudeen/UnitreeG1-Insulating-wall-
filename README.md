# G1 Insulation: teaching a humanoid to insulate prefab timber walls from teleoperated demonstrations

> **Draft.** This is the README for the CTRL Construction Robotics Hackathon (RWTH Aachen) submission for the OIKOS challenge. Results tables are filled in after the event.

A Unitree G1 humanoid stands at the factory's existing assembly table. It picks up a pre-cut insulation batt, places it into one bay of a horizontal timber-frame wall, presses it flush with both palms, and retracts. It learned this motion from **teleoperated human demonstrations** (ACT policy trained with LeRobot). Every run is scored automatically for **fill, edge gaps and flushness** with an RGB-D camera.

**Why this task:** insulating is repetitive, bent-over work; mineral wool irritates skin and lungs; and factories are short of labour. Soft, deformable batts are hard for classic automation. A humanoid can work at the **existing table without redesigning the line**.

## Results

*TBD: generated with `python fill_quality/summarise.py`.*

| Method | Runs | Success | Fill % | Max gap (mm) | Flush (mm) |
|---|---|---|---|---|---|
| ACT policy | – | – | – | – | – |
| Open-loop replay (baseline) | – | – | – | – | – |
| Human (reference) | – | – | – | – | – |

A run counts as a success when fill ≥ 95 %, the largest edge gap is ≤ 10 mm, and the mean flushness is within ±15 mm (see `configs/task.yaml`).

**Dataset:** `slolla1/G1_Dex3_InsulateBay` on Hugging Face *(TBD: confirm the ID)*
**Video:** *TBD*

## Pipeline

```
XR headset ──► xr_teleoperate (G1 arms + hands, Unitree balance controller) ──► raw episodes
          ──► unitree_lerobot convert ──► LeRobot dataset (HF Hub) ──► ACT training
          ──► offline eval ──► real-robot eval  ──► fill_quality/measure.py ──► results/runs.csv
```

## Repository layout

| Path | Contents |
|---|---|
| `configs/task.yaml` | **All** task parameters: arm, hand, frequency, task text, HF repo ID, training settings, fill-quality thresholds |
| `scripts/teleop_record.sh` | Teleoperation and recording (`--sim` for simulation, `--no-record` for practice) |
| `scripts/convert_and_push.sh` | Renumber episodes, convert to LeRobot format, push to HF |
| `scripts/train_act.sh` | Train ACT; any `--key=value` overrides the config |
| `scripts/eval_offline.sh` | Run the policy against a recorded episode (never moves the robot) |
| `scripts/eval_real.sh` | Real robot: `policy` or `replay` baseline; requires `--i-am-supervising` |
| `scripts/setup_network.sh` | Static IP on the robot subnet (on site only) |
| `fill_quality/` | Calibration, measurement and summary; see [fill_quality/README.md](fill_quality/README.md) |
| `sim/insulation_sim.py` | MuJoCo physics sim: G1 + Inspire hands at the event mock-up (stacked timber elements, rim at 81 cm), soft glass-wool batt, scripted two-palm presses, virtual top-down RGB-D camera |
| `sim/reach_check.py` | Reach map: how much of the bay the G1's hands can reach from one standing spot |
| `results/runs.csv` | One row per scored trial |
| `docs/SETUP.md` | Full setup (sim, teleop, training, scoring, robot bring-up) and the end-to-end workflow |
| `docs/training_pc.md` | Training on a desktop GPU or a Slurm cluster |
| `docs/one_pager.md` | One-page summary for the jury |

## Setup

Software we depend on: [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) (conda env `tv`), [unitree_lerobot](https://github.com/unitreerobotics/unitree_lerobot) with LeRobot v0.4.1 (env `unitree_lerobot`), and [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) installed in both envs. Full install steps, deviations from upstream and the robot bring-up are in [`docs/SETUP.md`](docs/SETUP.md).

## Running it

```bash
# 1. Network (on site)
scripts/setup_network.sh <wired-iface>        # then set robot.network_interface in configs/task.yaml

# 2. Collect demos             (conda activate tv)
scripts/teleop_record.sh                      # r = start, s = start/stop+save episode, q = quit

# 3. Convert + publish          (conda activate unitree_lerobot)
scripts/convert_and_push.sh

# 4. Train
scripts/train_act.sh

# 5. Evaluate
scripts/eval_offline.sh outputs/train/<job>
scripts/eval_real.sh --i-am-supervising policy outputs/train/<job>
scripts/eval_real.sh --i-am-supervising replay 0

# 6. Score each trial           (conda activate realsense-capture)
python fill_quality/measure.py --live --method policy
python fill_quality/summarise.py --out results/summary.md
```

## Demonstration protocol
- Same bay and same robot start pose every time. The batt is pre-cut about 1 cm oversize and placed on a taped mark, shifted by a few cm between episodes.
- One consistent strategy: pinch both short edges → lower into the bay → press with both palms (centre first, then edges) → retract.
- Each episode takes 20–40 s. Failed episodes are deleted immediately.

## Limitations and next steps
*TBD*

## Acknowledgements
Unitree Robotics (xr_teleoperate, unitree_lerobot, unitree_sdk2_python), Hugging Face LeRobot, OIKOS / Bien-Zenker / Hanse Haus, and the CTRL hackathon organisers.
