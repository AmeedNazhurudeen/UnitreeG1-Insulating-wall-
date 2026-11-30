# G1 Insulation Toolkit

> **Team project, CTRL Construction Robotics Hackathon, RWTH Aachen, November 2026.**
> Full write-up: **[docs/PROJECT.md](docs/PROJECT.md)** ·
> Trained model: [act_g1_insulation_push](https://huggingface.co/shivarudra28/act_g1_insulation_push) ·
> Datasets: [push](https://huggingface.co/datasets/tanayranjan/g1_insulation_push),
> [pull](https://huggingface.co/datasets/tanayranjan/g1_insulation_pull) ·
> Original repository: [LShivaRudra/g1-insulate-wall](https://github.com/LShivaRudra/g1-insulate-wall)

Teleoperate a Unitree **G1** (Inspire hands) with **Meta Quest 3 controllers**, record demonstrations,
convert them to a **LeRobot dataset**, and prepare **ACT** training and inference on this laptop.

Everything we wrote lives here. Unitree's own code (`xr_teleoperate`, `unitree_lerobot`, the SDK) is
**not** copied: we keep only our changes to it (`teleop_overlay/`) and small tools around it.

## Layout

```
g1-insulation-toolkit/
├── config/settings.env      every path, IP and constant, read by both Python and shell
├── g1kit/                   small shared Python library
│   ├── settings.py            loads config/settings.env
│   ├── robot_mode.py          read the robot's mode; Running(802) -> Regular(501) safely
│   ├── teleop_control.py      start / record / stop a running teleop (replaces r, s, q keys)
│   └── episodes.py            choose labeled-good episodes and stage copies of them
├── tools/                   command-line tools, one job each (Python)
│   ├── teleop_ctl.py          status | start | record | stop
│   ├── check_mode.py          is the robot in Regular mode? (--fix switches 802 -> 501)
│   ├── select_episodes.py     stage copies of good episodes for conversion
│   ├── checksums.py           prove the recordings were not modified
│   ├── verify_dataset.py      compare a converted dataset with its raw episode
│   ├── benchmark_inference.py ACT inference time on this GPU
│   └── overlay.py             keep xr_teleoperate in sync with teleop_overlay/
├── scripts/                 shell entry points
│   ├── launch_teleop.sh       preflight checks + start the teleop
│   ├── kill_teleop.sh         emergency kill (not an e-stop)
│   ├── convert_dataset.sh     staged episodes -> LeRobot dataset
│   ├── offline_eval.sh        run a policy over a recorded episode (never moves the robot)
│   └── run_tests.sh           the toolkit's tests
├── teleop_overlay/          our changes to Unitree's xr_teleoperate (same relative paths)
├── extras/locomotion/       opt-in Quest walking. NOT in use, see its README
├── docs/                    OPERATING.md  SAFETY.md  DATA_PIPELINE.md
└── tests/                   robot-mode rules, episode selection, checksums, settings
```

### Simulation, digital twin and measurement

These parts come from the earlier version of the project and keep their own settings file and scripts. Their guide is
[docs/EARLIER_PIPELINE.md](docs/EARLIER_PIPELINE.md).

| Path | What it holds |
|---|---|
| `sim/` | MuJoCo scene, reach study, Quest teleop in sim, game-controller digital twin |
| `fill_quality/` | RGB-D scoring of fill %, edge gaps and flushness |
| `configs/task.yaml` | settings for these parts (the toolkit uses `config/settings.env`) |
| `scripts/` | also holds their scripts; the toolkit's own are the five listed above |
| `patches/` | patches to Unitree code (see the warning below) |
| `robot/`, `results/`, `logs/` | camera server settings, scored runs, log folder |

> **Warning: tracking guard.** `patches/xr_teleoperate_tracking_guard.patch` holds the arms still when the headset
> reports impossible wrist positions. That check is **not** in `teleop_overlay/`, and `tools/overlay.py apply` replaces
> the file the patch changes. Review this before running the toolkit's teleop on a robot.

For the same job, prefer the toolkit's scripts: `convert_dataset.sh` over `convert_and_push.sh`, and `offline_eval.sh`
over `eval_offline.sh`.

## Quick start

Tools run with the teleop Python (`conda activate tv`) unless noted. Paths below are relative to this folder.

```bash
# 1. Record (robot in Regular mode, camera server + hand service running on the robot PC)
scripts/launch_teleop.sh --record      # preflight, then start; nothing moves yet
tools/teleop_ctl.py start              # Quest on, in VR, area clear: arms follow the controllers
tools/teleop_ctl.py record             # start an episode; run again to save it
tools/teleop_ctl.py stop               # saves a running episode, shuts down cleanly

# 2. Make a dataset (originals are only read)
tools/select_episodes.py --scenarios S0,S1 --out <staging>/push/slide_seat_push
scripts/convert_dataset.sh <staging>/push local/g1_insulation_push

# 3. After training: check the policy offline, then time it
scripts/offline_eval.sh <run>/checkpoints/last/pretrained_model local/g1_insulation_push
```

Full procedures: [docs/OPERATING.md](docs/OPERATING.md). Read [docs/SAFETY.md](docs/SAFETY.md) before touching the robot.

## Environments

| Used for | Python | Where |
|---|---|---|
| teleop, `tools/teleop_ctl.py`, `check_mode.py` | conda env `tv` | `G1_TELEOP_PYTHON` |
| conversion, training, inference | `lerobot_convert/env_unitree_lerobot` | `G1_LEROBOT_PYTHON` |
| `select_episodes.py`, `checksums.py`, `overlay.py`, tests | any Python 3.10+ | |

## Status

| Part | State |
|---|---|
| Teleop with Quest controllers, recording | working (13 episodes recorded) |
| Dataset conversion to LeRobot format | working, verified against raw data |
| ACT training | [trained model published](https://huggingface.co/shivarudra28/act_g1_insulation_push) (20,000 steps); not yet validated on the robot |
| Offline inference | working |
| **Real-robot inference** | **not built.** Unitree's `eval_g1.py` is out of sync with its own helpers and fails as shipped; a runner on our teleop stack is still to be written |
| Quest walking | built, **unused**: the robot's forward-motion incident is unexplained |

## Tests

```bash
scripts/run_tests.sh        # 13 tests, no robot or GPU needed
```
The teleop changes have their own tests in `teleop_overlay/teleop/tests/`; they run inside `xr_teleoperate` after `tools/overlay.py apply`.
