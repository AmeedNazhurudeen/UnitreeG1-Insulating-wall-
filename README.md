<p align="center">
  <img src="docs/showcase/hero.webp" width="100%" alt="Teaching a humanoid to install insulation: VR operator, robot head camera and policy rollout">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/robot-Unitree%20G1-0b5cad?style=for-the-badge" alt="Unitree G1">
  <img src="https://img.shields.io/badge/teleop-Meta%20Quest%203-1c1e21?style=for-the-badge" alt="Meta Quest 3">
  <img src="https://img.shields.io/badge/policy-ACT-7a3db8?style=for-the-badge" alt="ACT">
  <img src="https://img.shields.io/badge/data-LeRobot-f0b042?style=for-the-badge" alt="LeRobot">
  <img src="https://img.shields.io/badge/sim-MuJoCo-2f8f5b?style=for-the-badge" alt="MuJoCo">
</p>

<p align="center">
  <b>CTRL Construction Robotics Hackathon · RWTH Aachen · November 2026</b><br>
  Challenge by Bien-Zenker and Hanse Haus
</p>

<p align="center">
  <a href="docs/showcase/demo.mp4"><b>▶ Full demo video</b></a> ·
  <a href="docs/showcase/G1_Wall_Insulation.pdf"><b>Slides</b></a> ·
  <a href="https://huggingface.co/shivarudra28/act_g1_insulation_push"><b>Trained model</b></a> ·
  <a href="https://huggingface.co/datasets/tanayranjan/g1_insulation_push"><b>Dataset</b></a> ·
  <a href="docs/PROJECT.md"><b>Full write-up</b></a>
</p>

Insulating a timber wall means bending over a table and pressing itchy, floppy wool into every bay by hand.
We set out to teach a **humanoid robot** to do it by **showing it how**.

<p align="center">
  <img src="docs/showcase/stats.webp" width="100%" alt="13 episodes, 13,708 frames, 20,000 training steps, 52 million parameters, 0.046 final loss">
</p>

## From headset to policy

<p align="center">
  <img src="docs/showcase/pipeline.webp" width="100%" alt="Pipeline: Quest 3, teleoperate, record, convert, train, rollout">
</p>

### 1 · A human demonstrates

Quest 3 controllers guide the G1's arms while the operator works through the robot's task.

<img src="docs/showcase/collect.webp" width="100%" alt="Operator in a VR headset beside the robot head camera view">

### 2 · Every attempt becomes data

<img src="docs/showcase/episodes.webp" width="100%" alt="Eight push demonstrations playing side by side">

A second task, pulling the insulation back and fitting it, was recorded too.

<img src="docs/showcase/pull.webp" width="100%" alt="Robot head camera view of the pull task">

### 3 · The policy learns

<img src="docs/showcase/training.webp" width="100%" alt="Training loss falling to 0.046 over 20,000 steps">

### 4 · The robot tries it

<img src="docs/showcase/rollout.webp" width="100%" alt="The G1 running the learned policy over the insulation">

> **What this shows, and what it does not.** The team's demo video presents this as an autonomous rollout of the
> learned policy: no teleoperation, real time. **No success rate or fill quality was measured**, and the presentation
> slides describe the model as not yet verified.

## The setup

<table>
  <tr>
    <td width="25%"><img src="docs/showcase/photo_robot.jpg" alt="Unitree G1 humanoid"></td>
    <td width="25%"><img src="docs/showcase/photo_lifting.jpg" alt="G1 handling an insulation batt"></td>
    <td width="25%"><img src="docs/showcase/photo_vr.jpg" alt="Teleoperation with a Meta Quest 3"></td>
    <td width="25%"><img src="docs/showcase/photo_setup.jpg" alt="Timber elements and insulation at the event"></td>
  </tr>
  <tr>
    <td align="center">Unitree G1</td>
    <td align="center">Handling the batt</td>
    <td align="center">VR teleoperation</td>
    <td align="center">The timber elements</td>
  </tr>
</table>

## Designed in simulation first

A MuJoCo model showed the palms reach only about **18 cm into the 51.8 cm bay**. That led to a two-motion plan:
push the batt over the bay, walk round, then pull and press it in.

<table>
  <tr>
    <td width="55%"><img src="docs/showcase/concept.webp" alt="Concept animation of the push, pull and press plan"></td>
    <td width="45%"><img src="docs/reach_map.png" alt="Reach map of the G1 palms over the bay"></td>
  </tr>
  <tr>
    <td align="center">Concept animation (not physics)</td>
    <td align="center">Where each palm can reach</td>
  </tr>
</table>

## Where it stands

| | Part |
| :---: | --- |
| ✅ | Quest controller teleoperation and recording |
| ✅ | Dataset conversion, checked against the raw data |
| ✅ | ACT policy trained for 20,000 steps and published |
| 🟡 | Rollout on the G1: shown in the demo video, success not measured |
| ✅ | MuJoCo simulation and reach study |
| 🟡 | Fill-quality scorer: tested on synthetic images only |
| ⬜ | Measured on-robot validation, and more demonstrations |

<details>
<summary><b>📽️ Presentation slides (click to open)</b></summary>
<br>
<img src="docs/showcase/slides/slide_01.jpg" width="49%" alt="Slide 1"> <img src="docs/showcase/slides/slide_02.jpg" width="49%" alt="Slide 2">
<img src="docs/showcase/slides/slide_03.jpg" width="49%" alt="Slide 3"> <img src="docs/showcase/slides/slide_04.jpg" width="49%" alt="Slide 4">
<img src="docs/showcase/slides/slide_05.jpg" width="49%" alt="Slide 5"> <img src="docs/showcase/slides/slide_06.jpg" width="49%" alt="Slide 6">
<img src="docs/showcase/slides/slide_07.jpg" width="49%" alt="Slide 7"> <img src="docs/showcase/slides/slide_08.jpg" width="49%" alt="Slide 8">
<img src="docs/showcase/slides/slide_09.jpg" width="49%" alt="Slide 9"> <img src="docs/showcase/slides/slide_10.jpg" width="49%" alt="Slide 10">
</details>

<!-- data-here -->

<!-- code-start -->
## Run the code

> [!WARNING]
> This moves a real humanoid. Read [docs/SAFETY.md](docs/SAFETY.md) first. The headset tracking guard in
> `patches/xr_teleoperate_tracking_guard.patch` is **not** in `teleop_overlay/`, and `tools/overlay.py apply` replaces
> the file it changes.

```bash
scripts/run_tests.sh                    # toolkit tests, no robot or GPU needed
scripts/launch_teleop.sh --record       # preflight, then start; nothing moves yet
```

| Guide | Covers |
| --- | --- |
| [docs/TOOLKIT.md](docs/TOOLKIT.md) | The final toolkit: layout, quick start, environments |
| [docs/OPERATING.md](docs/OPERATING.md) | Operating the robot |
| [docs/DATA_PIPELINE.md](docs/DATA_PIPELINE.md) | Recordings to LeRobot datasets |
| [docs/EARLIER_PIPELINE.md](docs/EARLIER_PIPELINE.md) | Simulation, digital twin and measurement |
<!-- code-end -->

## Team

**Varun Teja Kondra · Tanay Ranjan · Shiva Rudra Lolla · Ameed Nazhurudeen Sheikh Ali**

Code authorship is preserved in the commit history. The datasets are published by
[tanayranjan](https://huggingface.co/tanayranjan) and the model by
[shivarudra28](https://huggingface.co/shivarudra28). Original repository:
[LShivaRudra/g1-insulate-wall](https://github.com/LShivaRudra/g1-insulate-wall).

Built on Unitree Robotics' `xr_teleoperate`, `unitree_lerobot` and SDK, Hugging Face LeRobot and Google DeepMind MuJoCo.
Thanks to CTRL, Bien-Zenker and Hanse Haus.
