# MuJoCo simulation

A MuJoCo model of the event setup: a Unitree G1 humanoid (29 DoF) with Inspire RH56DFQ hands, standing at a prefab timber element and pressing a glass-wool batt into it. Use it to:

- check what the robot can reach before using the real robot (`sim/reach_check.py`),
- watch a scripted two-palm press on a soft batt (`sim/insulation_sim.py`),
- record scripted demonstrations without any headset (`sim/scripted_demo.py`),
- practise VR teleoperation with a Meta Quest 3 and record sim demos (`sim/teleop_sim.py`, see [VR_TELEOP.md](VR_TELEOP.md)),
- mirror the real robot and steer it safely (`sim/digital_twin.py`, see [GAMEPAD_TWIN.md](GAMEPAD_TWIN.md)),
- render a concept animation of the task (`sim/concept_video.py`).

Install: [SETUP.md](SETUP.md) sections 1-2. Run everything from the repo root.

![Reach map: where two palms reach in the bay](reach_map.png)

## Scene

All values are in [`configs/task.yaml`](../configs/task.yaml) under `scene:` (metres) and were measured on the real setup:

| | |
|---|---|
| Elements | Two identical closed timber elements stacked on a plinth. **The top one is insulated.** |
| Element size | 131 × 61.8 cm outside, **121 × 51.8 cm clear inside**, 5 cm timber |
| Element height | 12.8 cm total, **11.7 cm inner depth** (about 1.1 cm board) |
| Heights from the floor | Lower element rim **68.2 cm**, top element rim **81.0 cm**, bay floor of the top element about 69.3 cm |
| Robot | Faces the long (131 cm) side, toes at the element edge (`toe_to_table_edge`) |
| Batt | Brown glass wool, cut to the inner size **121 × 51.8 × 11.7 cm** (snug fit), about 1.5 kg |

Photos of the real setup the scene was measured from: [`photos/`](photos) (e.g. [1](photos/event_setup_1.jpg), [4](photos/event_setup_4.jpg)).

**What is modelled**
- **Robot:** G1 29-DoF with Inspire DFQ hands (Unitree's model from `unitree_ros`), or Dex3 hands with `--hand dex3` (xr_teleoperate's model).
- **Body:** the pelvis is fixed in the standing pose, legs and waist are held, as Unitree's balance controller does during arm teleoperation.
- **Arms and hands:** joint PD plus gravity compensation, with gains like xr_teleoperate's.
- **Batt:** a soft FEM body that deforms when pressed (`--rigid-batt` makes it a rigid box, which runs in real time).
- **Collisions:** the robot collides with the elements and the batt, not with itself.
- **Camera:** a virtual top-down RGB-D camera, for the fill-quality scorer.

**Not modelled:** balance and stepping (the teleop sims fake walking with a slide joint under the pelvis), real hand-motor dynamics, friction of the batt against the frame.

## Commands

```bash
conda activate tv            # or g1sim, see SETUP.md section 2
cd ~/Documents/g1-insulation

python sim/insulation_sim.py                    # viewer: scripted two-palm presses on the soft batt
python sim/insulation_sim.py --rigid-batt       # real time (the soft batt runs ~4.5x slower than real time)
python sim/insulation_sim.py --diag             # per press: force on wool vs. timber, batt compression
python sim/insulation_sim.py --idle             # just hold the standing pose
python sim/insulation_sim.py --hand dex3        # Unitree Dex3 hands instead of Inspire
python sim/insulation_sim.py --headless --snapshot results/sim_frames   # top-down RGB-D before/after, no viewer;
                                                # prints the two fill_quality/ commands that score them

python sim/reach_check.py                       # reach map -> results/reach_map.png
python sim/reach_check.py --view                # also animate the reachable presses in the viewer
python sim/reach_check.py --sweep               # reach vs. element height and standing distance
python sim/reach_check.py --element-top 0.75    # any scene value can be overridden on the command line

python sim/concept_video.py                     # concept animation -> docs/concept_slide_press.mp4
```

Change the geometry, batt or hand in `configs/task.yaml`; every script picks it up.

## Scripted demonstrations (no headset)

```bash
conda activate tv
scripts/scripted_record_sim.sh --episodes 3                 # soft batt, ~2 min per episode
scripts/scripted_record_sim.sh --episodes 50 --batt rigid   # fast (~5 s each), but a rigid batt is flush by construction
```

The batt starts loosely in the bay (a few mm offset, dropped from up to 2.5 cm). The robot presses it flush with both palms at the reachable spots (physics only, nothing attached) and prints how flush it ends up against the rim. Episodes go to `paths.data_root_sim_press` in xr_teleoperate's format, so the converter and ACT training take them unchanged:

```bash
conda activate unitree_lerobot
scripts/convert_and_push_sim.sh --press          # -> dataset.hf_repo_id_sim_press, local only unless --push
```

It does **not** pick up or carry the batt: from one spot the palms reach only ~18 cm into the 51.8 cm bay, so the batt's centre of mass ends up well past where the hands can hold it.

## Teleoperation in the sim

`sim/teleop_sim.py` is the sim version of xr_teleoperate's `teleop_hand_and_arm.py`: a Meta Quest 3 (controllers or hand tracking) drives the same arm IK and Inspire hand retargeting, the headset shows the sim robot's head camera, and episodes are recorded in the same format. Full guide: [VR_TELEOP.md](VR_TELEOP.md) section 2.

```bash
scripts/teleop_record_sim.sh --no-record             # practise
scripts/teleop_record_sim.sh                         # record to paths.data_root_sim
scripts/teleop_record_sim.sh --fake-tele --episodes 3 --episode-seconds 6    # no headset: tests the plumbing only
```

## Findings

- **Reach is the main limit.** With arms only, from the long side, two palms reach about **18 cm into the 51.8 cm bay**, and one palm covers about ±50 cm of the 121 cm length.
  - Toes 5 cm under the overhang only get to 23 cm, and no rim height from 0.70 to 0.95 m gets past about 28 cm.
  - Standing back from the table costs reach fast: 18 cm at 0, 8 cm at 10 cm back, 0 at 20 cm back.
  - So the far part of the bay needs a different strategy. This is why the final task is **slide_in + seat_press** (push the batt over from the far side, then walk round and pull / press it in from the near side; see [DEMO_SCRIPT.md](DEMO_SCRIPT.md)).
- **Wrist clearance:** pressing closer than about 12 cm to the near edge puts the wrists on the timber, because the Inspire palm centre is 11 cm ahead of the wrist. The scripted presses use rows at 12 and 16 cm.
- **Elbows:** reaching into the near part of the bay with arms only drops the elbows onto the wall plate. The IK keeps the elbows above the rim.
- **Hands:** the Inspire can press palm-down (its thumb is only ~1 cm proud of the palm). The Dex3 can't: its thumb sticks out about 6 cm, so the sim presses with the back of the Dex3 hand.
- **Batt stiffness:** the coarse FEM batt is stiffer than real wool. About 12 N of palm force sinks it only 2-4 mm, and softer settings (1000 Pa) go unstable. Treat compression values as qualitative.
- **Press force:** with xr_teleoperate-level gains, one press gives about 10-24 N on soft wool (35-55 N on the rigid batt).

## Troubleshooting

- **Viewer crashes with a GLib/GSettings error:** `export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas`.
- **Headless or over SSH:** `MUJOCO_GL=egl python sim/insulation_sim.py --headless ...`.
- **`missing ...inspire_hand_DFQ.urdf`:** clone `unitree_ros_g1` as in SETUP.md section 1, or fix `paths.unitree_ros`.
- **Soft batt "unstable" warnings:** keep `batt_young` at 2500 Pa or more, and `batt_mass` at about 1 kg or more.
- **`warning: the sim runs Nx slower than real time`:** use the rigid batt, `--no-viewer`, or a lower `robot.frequency`.

**Implementation notes** (in case you build your own scene):
- The robot models ship with no joint armature or damping, so the sim adds both; joint PD is unstable without them.
- Robot self-collision is off: the coarse collision boxes grind at the pelvis and hips.
- MuJoCo 3.17 flex elasticity needs `integrator="discrete"`.
- The flex grid spacing must be larger than the collision-sphere diameter (sphere radius about half the spacing). A full-size batt uses 2.5 cm spheres on a 5.5 cm grid with 2 layers.
- The last built scene is written to `sim/_last_scene.xml` for debugging: `python -m mujoco.viewer --mjcf sim/_last_scene.xml`.
