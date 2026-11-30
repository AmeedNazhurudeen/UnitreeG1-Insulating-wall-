# G1 Wall Insulation: project record

Team project from the **CTRL Construction Robotics Hackathon** (RWTH Aachen, November 2026), for the **OIKOS**
challenge (Bien-Zenker, Hanse Haus): a **Unitree G1 humanoid** insulating a prefab timber-frame wall, learning the
motion from human demonstrations.

![Concept animation frames of the push, pull and press task](concept_slide_press.jpg)

*Concept animation, not physics. [Watch the video](concept_slide_press.mp4).*

## Problem

In the factory a timber-frame wall lies flat on a table. Workers press oversize insulation batts by hand into the bays
between the studs. The work is repetitive and bent-over, the fibres irritate skin and lungs, and labour is short.
Classic automation struggles with soft, deformable material.

## Hardware and software

| Area | Used |
| --- | --- |
| Robot | Unitree G1 (29 degrees of freedom), Inspire RH56DFQ hands |
| Camera | Intel RealSense D435i head camera, 640x480 at 30 fps |
| Teleoperation | Meta Quest 3, Unitree `xr_teleoperate` |
| Simulation | MuJoCo |
| Learning | LeRobot, ACT (Action Chunking with Transformers) |
| Code | Python and shell scripts |

## Reach study

In simulation of the measured mock-up, the palms reach only about 18 cm into the 51.8 cm bay from one standing spot.
The task was therefore split into two motions: `slide_in` (push the batt over the bay from the far side) and
`seat_press` (walk round, pull it in and press it flush).

![Reach map of the G1 palms over the wall bay](reach_map.png)

## Pipeline

```mermaid
flowchart LR
    A[Meta Quest 3 controllers] --> B[G1 teleoperation]
    B --> C[Episodes: camera and joints, 30 Hz]
    C --> D[Select good episodes]
    D --> E[LeRobot dataset]
    E --> F[ACT training]
    F --> G[Trained policy]
    G -. in demo video, not measured .-> H[Rollout on the robot]
```

## Data

| Dataset on Hugging Face | Episodes | Frames | Published by |
| --- | --- | --- | --- |
| [g1_insulation_push](https://huggingface.co/datasets/tanayranjan/g1_insulation_push) | 8 | 13,708 | tanayranjan |
| [g1_insulation_pull](https://huggingface.co/datasets/tanayranjan/g1_insulation_pull) | 1 | 2,803 | tanayranjan |

Each frame holds a 26-value robot state (14 arm joints, 12 hand values), a 26-value action and one RGB head-camera
image. No depth was recorded. 13 episodes were recorded in total; failed and truncated ones were left out.

## Trained model

[shivarudra28/act_g1_insulation_push](https://huggingface.co/shivarudra28/act_g1_insulation_push), published by
shivarudra28. Figures are from its model card and training config.

| Setting | Value |
| --- | --- |
| Policy | ACT, ResNet-18 vision backbone, chunk size 100 |
| Input | head camera image and 26-value joint state |
| Output | 26-value joint position actions |
| Training data | the push dataset (8 episodes) |
| Training | 20,000 steps, batch size 64, learning rate 4e-5, about 93 epochs |
| Hardware and time | one NVIDIA A40, about 2.5 hours |
| Final training loss | 0.046 |
| Checkpoints | steps 5,000, 10,000, 15,000 and 20,000 |

A low training loss does not show that the robot can do the task. No real-robot success rate is reported in the
repository or the model card.

## Status

| Part | State |
| --- | --- |
| Quest controller teleoperation and recording | working |
| Dataset conversion, checked against raw data | working |
| ACT training on the push task | done (model on Hugging Face) |
| Offline policy check tool | working |
| Rollout of the learned policy on the robot | shown in the team's [demo video](showcase/demo.mp4); success not measured |
| Pull task model | not trained from the published data; one episode is too few |
| MuJoCo simulation and reach study | tested |
| Digital twin with game controller | mirror tested on the robot; motion tested against a fake robot |
| Fill-quality scorer (RGB-D) | tested on synthetic frames: a 40 mm gap read as 41 mm |
| Quest walking | built, not used |

The status rows come from the team's documentation of 28 and 29 November 2026 and the published model.

## Safety

The robot fell once while walking under the opt-in Quest walking, and once walked forward on its own. The likely cause
of the second event was the wrong robot mode; this was not proven. See [SAFETY.md](SAFETY.md).

## Git history

The original repository had three branches with separate histories. This copy combines them into `main`.

| Original branch | Contents | Last commit | Date | Author | In `main` now |
| --- | --- | --- | --- | --- | --- |
| `main` | Final toolkit: Quest teleoperation, data pipeline, inference preparation | `ae0a4e3` | 29 Nov | Tanay Ranjan | all files |
| `backup/main-before-toolkit` | Simulation, digital twin, fill-quality scorer, event documentation | `d37cf26` (5 commits) | 27 to 28 Nov | LShivaRudra | all files; its README is now [EARLIER_PIPELINE.md](EARLIER_PIPELINE.md) |
| `g1-insulate-wall` | Full copy of `xr_teleoperate` with Quest controller and walking changes | `98b89df` | 29 Nov | Tanay Ranjan | history only; see below |

The team's changes on `g1-insulate-wall` are already in `teleop_overlay/` and `extras/locomotion/`, either identical or
in a later version. The rest of that branch was Unitree's code, so its files were not copied. The old branch tips are
kept as the tags `archive/g1-insulate-wall` and `archive/main-before-toolkit`.

The original repository is [LShivaRudra/g1-insulate-wall](https://github.com/LShivaRudra/g1-insulate-wall).

## Credits

This is team work: Varun Teja Kondra, Tanay Ranjan, Shiva Rudra Lolla and Ameed Nazhurudeen Sheikh Ali. Code
authorship is preserved in the commit history.

- Code: LShivaRudra and Tanay Ranjan (commit authors)
- Datasets: [tanayranjan](https://huggingface.co/tanayranjan)
- Trained model: [shivarudra28](https://huggingface.co/shivarudra28)
- This copy and project page: Ameed Nazhurudeen ([GitHub](https://github.com/AmeedNazhurudeen), [Hugging Face](https://huggingface.co/AmeedNazhurudeen))

Built on Unitree Robotics' `xr_teleoperate`, `unitree_lerobot`, `unitree_sdk2_python` and `unitree_ros`, Hugging Face
LeRobot and Google DeepMind MuJoCo. Third-party code keeps its own licence files.
