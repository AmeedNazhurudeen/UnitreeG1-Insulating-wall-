# G1 insulation sim (MuJoCo)

A MuJoCo simulation of a Unitree G1 humanoid with Inspire RH56DFQ hands, insulating a prefab timber-frame element. The robot stands at the long side of the element and presses a soft glass-wool batt into the bay with both palms. The sim also checks how much of the bay the arms can reach from one standing spot.

![Reach map](docs/reach_map.png)

## Scene

All values are in [`configs/task.yaml`](configs/task.yaml) under `scene:` (metres) and were measured on the real setup:

| | |
|---|---|
| Elements | Two identical closed timber elements stacked on a plinth. **The top one is insulated.** |
| Element size | 131 × 61.8 cm outside, **121 × 51.8 cm clear inside**, 5 cm timber |
| Element height | 12.8 cm total, **11.7 cm inner depth** (about 1.1 cm board) |
| Heights from the floor | Lower element rim **68.2 cm**, top element rim **81.0 cm**, top element bay floor about 69.3 cm |
| Robot | Faces the long (131 cm) side, toes at the element edge (`toe_to_table_edge`) |
| Batt | Brown glass wool, cut to the inner size **121 × 51.8 × 11.7 cm** (snug fit), about 1.5 kg |

**What's modelled:**
- **Robot:** G1 29-DoF with Inspire DFQ hands (Unitree's official model), or Dex3 hands with `--hand dex3`.
- **Body:** the pelvis is fixed in the standing pose, with legs and waist held, as Unitree's balance controller does during arm teleoperation.
- **Arms and hands:** joint PD plus gravity compensation, with gains like Unitree's xr_teleoperate.
- **Batt:** a soft FEM body that deforms when pressed. `--rigid-batt` makes it a rigid box.
- **Collisions:** the robot collides with the elements and the batt, but not with itself.
- **Demo:** scripted two-palm presses at reachable spots.
- **Camera:** a virtual top-down RGB-D camera.

**Not modelled:** balance and stepping, real hand-motor dynamics, and friction of the batt against the frame.

## Setup

Tested on Ubuntu 24.04 with Python 3.10 and MuJoCo 3.17.

```bash
cd ~/Documents
git clone <this-repo-url> g1-insulation-sim

# robot models (paths are set in configs/task.yaml -> paths)
git clone https://github.com/unitreerobotics/xr_teleoperate.git                 # G1 + Dex3 MJCF (arm IK)
git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_ros.git unitree_ros_g1
(cd unitree_ros_g1 && git sparse-checkout set robots/g1_description)              # G1 + Inspire DFQ URDF

# Python env
conda create -y -n g1sim python=3.10
conda activate g1sim
pip install -r g1-insulation-sim/sim/requirements.txt
```

## Usage

```bash
cd ~/Documents/g1-insulation-sim
python sim/insulation_sim.py                    # viewer: scripted two-palm presses on the soft batt
python sim/insulation_sim.py --rigid-batt       # real time (the soft batt runs ~4.5x slower than real time)
python sim/insulation_sim.py --diag             # per press: force on wool vs. timber, batt compression
python sim/insulation_sim.py --idle             # just hold the standing pose
python sim/insulation_sim.py --hand dex3        # Unitree Dex3 hands instead of Inspire
python sim/insulation_sim.py --headless --snapshot results/frames   # top-down RGB-D before/after, no viewer

python sim/reach_check.py                       # reach map -> results/reach_map.png
python sim/reach_check.py --view                # also animate the reachable presses in the viewer
python sim/reach_check.py --sweep               # reach vs. element height and standing distance
python sim/reach_check.py --element-top 0.75    # any scene value can be overridden on the command line
```

Change the geometry, batt or hand in `configs/task.yaml`; both scripts pick it up.

## Findings

- **Reach is the main limit.** With arms only, from the long side, two palms reach about **18 cm into the 51.8 cm bay**, and one palm covers about ±50 cm of the 121 cm length.
  - Toes 5 cm under the overhang only get to 23 cm, and no rim height from 0.70 to 0.95 m gets past about 28 cm.
  - The far part of the bay needs a different strategy: work from both long sides, push the batt across, or step.
- **Wrist clearance:** pressing closer than about 12 cm to the near edge puts the wrists on the timber, because the Inspire palm centre is 11 cm ahead of the wrist. The scripted presses therefore use rows at 12 and 16 cm.
- **Hands:** the Inspire can press palm-down. The Dex3 can't, because its thumb sticks out about 6 cm from the palm (the sim presses with the back of the Dex3 hand).
- **Batt stiffness:** the coarse FEM batt is stiffer than real wool. About 12 N of palm force sinks it only 2–4 mm, and softer settings (1000 Pa) go unstable, so treat compression values as qualitative.

## Troubleshooting

- **Viewer crashes with a GLib/GSettings error:** `export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas`.
- **Headless or over SSH:** `MUJOCO_GL=egl python sim/insulation_sim.py --headless ...`.
- **`missing ...inspire_hand_DFQ.urdf`:** clone `unitree_ros_g1` as above, or fix `paths.unitree_ros`.
- **Soft batt "unstable" warnings:** keep `batt_young` at 2500 Pa or more, and `batt_mass` at about 1 kg or more.
- **Implementation notes:**
  - The robot models ship with no joint armature or damping, so the sim adds both; joint PD is unstable without them.
  - MuJoCo flex elasticity needs `integrator="discrete"`.
  - The flex grid spacing must exceed the collision-sphere diameter.
