# Game controller + digital twin: steer the real G1 and record demos

This is how we recorded the real-robot demonstrations. No VR headset: an ordinary game controller (Xbox / PlayStation style, USB or Bluetooth) steers a **digital twin** of the robot on the laptop, and the real robot's arms follow the twin. The twin shows the robot inside the measured scene, so you can see the table, the bay and the arms from any angle, and it blocks moves that would hit something.

```
 real G1 ── rt/lowstate, rt/inspire/state, odometry (DDS) ──► digital twin (MuJoCo, laptop)
                                                                 ▲   │
                            game controller (/dev/input/js*) ────┘   │  only in `live`, only with --send-real:
                            or viewer sliders / terminal commands     │  arm targets on rt/arm_sdk (250 Hz),
                                                                      │  hand targets on rt/inspire/cmd,
 real G1 ◄────────────────────────────────────────────────────────────┘  walking velocity via Unitree's LocoClient
     │
     └── head camera (teleimager on PC2, ZMQ) + joint states ──► recorder (30 Hz, xr_teleoperate episode format)
```

- **Unitree's own controllers keep the robot standing and walking.** The twin never commands the legs or the waist. Arms go through `rt/arm_sdk`, the same channel xr_teleoperate uses with `--motion`. Walking sends only a velocity to Unitree's locomotion controller.
- **The recorded episodes have the same format as xr_teleoperate's** (`episode_XXXX/data.json` + `colors/`), so conversion, training and evaluation are unchanged.

Code: [`sim/digital_twin.py`](../sim/digital_twin.py) (twin, safety, walking, recorder, replay), [`sim/gamepad.py`](../sim/gamepad.py) (reads the controller), [`sim/gamepad_arms.py`](../sim/gamepad_arms.py) (sticks to palm targets to arm joints, with table rules).

## 0. Requirements

- Laptop set up as in [SETUP.md](SETUP.md) sections 1-3 (`tv` env with MuJoCo and `unitree_sdk2py`).
- Robot connected and both PC2 services running (camera server, Inspire hand service): [ROBOT.md](ROBOT.md).
- The robot standing in Unitree's balance mode (walking FSM 500 / 501), on a hoist with some slack, **someone at the e-stop**.
- A game controller. Test it first:
  ```bash
  conda activate tv && cd ~/Documents/g1-insulation
  python sim/gamepad.py          # press every button and move every stick: the printed names must match the table below
  ```
  If a button is wrong, fix the numbers for your layout in `PROFILES` at the top of `sim/gamepad.py` (Xbox and PlayStation layouts are included and picked automatically from the controller's name).

## 1. Modes

The twin is always in one of three modes. You switch by typing in the terminal (then Enter).

| Mode | Twin | Real robot |
|---|---|---|
| `mirror` (start) | copies the real robot: all 29 joints, body orientation (IMU) and both hands | nothing is sent |
| `edit` | you move the twin freely (controller, viewer sliders, `set`) | nothing is sent: use this to try a motion first |
| `live` | you move the twin | **the real arms and hands follow** (needs `--send-real`) |

## 2. Start

```bash
conda activate tv && cd ~/Documents/g1-insulation
python sim/digital_twin.py                               # mirror only: safe, nothing can be sent
scripts/record_demos.sh 0.30                             # the recording setup we used (see section 5)
```

`scripts/record_demos.sh <stand-back>` checks the controller and the robot connection, then runs
`python sim/digital_twin.py --send-real --gamepad --record --stand-back <stand-back>` plus any extra arguments.

**`--stand-back` must match reality.** It is the distance (m) from the robot's toe tips to the table's near edge. The twin places its virtual table with it; if it is wrong, the table rules protect the wrong place. `live` is refused when the twin's arms would touch something at the real arm pose, which usually means `--stand-back` is wrong.

Then:
1. Type `live`. The twin snaps to the real arms, and over 2 s the arm control blends from Unitree's controller to ours, holding the current pose (no jump).
2. Press **START** on the controller: the palms glide to the ready pose in front of the chest.
3. Type `walk` to allow walking with the D-pad / bumpers.

## 3. Controller

Both palms move **together** (the job is two-handed: push the batt over, press it flat). The sticks move a target point for each palm; inverse kinematics turns the two targets into the 14 arm joint angles.

| Input | Does |
|---|---|
| **Left stick** | up/down = palms forward / back, left/right = palms sideways (both together) |
| **Right stick** | up/down = palms up / down, left/right = palms further apart / closer together |
| **RT** (right trigger) | press down (pull harder = faster) |
| **LT** held | slow, precise mode (30 % speed) |
| **X** | palms DOWN (press pose), smooth 1 s turn |
| **Y** | palms FORWARD (push pose) |
| **START** | both palms back to the ready pose |
| **D-pad** | walk: up/down = forward / back, left/right = sideways (after `walk`) |
| **LB / RB** | turn left / right (after `walk`) |
| **A** | start recording an episode |
| **B** | stop and save the episode |
| **BACK** | **STOP everything**: walking halted, arms frozen where they are, the current recording thrown away |

PlayStation names: A = Cross, B = Circle, X = Square, Y = Triangle, LB/RB = L1/R1, LT/RT = L2/R2, BACK = Share/View, START = Options/Menu.

**Table rules** (relative to the virtual table): a palm cannot go through the table's front face, cannot go lower than 5 cm above the timber rim, and over the bay it may go down to `--press-depth` (default 3 cm, max 6 cm) below the rim to press into the wool. Elbows stay above the rim while a palm is over the table. These rules only apply when facing the bay from the near side; behind the flat surface only the twin's collision checks protect.

Without a controller you can move the twin with the viewer's **Control** panel sliders (right side), by double-clicking a forearm / hand and Ctrl+right-dragging it, or with `set <joint> <rad>` in the terminal.

## 4. Terminal commands

| Command | Does |
|---|---|
| `live` / `stop` | real arms follow the twin / glide back to the pose they had when `live` started, then hand control back to Unitree over 2 s |
| `edit` / `mirror` | move the twin without sending / twin copies the robot again |
| `set <joint> <rad>` | move one twin joint target, e.g. `set left_elbow 0.6` (part of the name is enough) |
| `walk` | walking on / off (refused unless the locomotion FSM is 500 or 501) |
| `move <vx> <vy> <wz> <s>` | walk at this velocity for s seconds (max 3 s), e.g. `move 0.1 0 0 2` |
| `halt` | stop walking now |
| `zero` | re-zero the twin's heading and position (puts it back on its start spot) |
| `spot near` / `spot far` | the robot now stands on floor mark B (near side of the bay) / A (behind the flat surface): the twin jumps there |
| `rec` / `save` / `discard` | same as A / B / BACK for recording |
| `phase <name>` | set which phase the next recording is (e.g. `phase seat_press`) |
| `play <episode dir>` | replay a recorded episode's arm motion (in `edit`: twin only, in `live`: the real robot). The arms glide to the first frame first |
| `q` | quit (arms return and are released first) |

Viewer keys for walking (after `walk`, click the viewer window first, hold the key): Up/Down = forward / back, Left/Right = sideways, `,` / `.` = turn, SPACE = stop.

## 5. Recording

With `--record` the recorder writes 30 Hz episodes: the robot's head-camera image (from teleimager on PC2), the real arm and hand joint states, and the commanded arm and hand targets.

- **Phases.** One trial of our task is two recorded phases, `slide_in` and `seat_press` (`--phases`, default `slide_in,seat_press`). Each phase is its own dataset folder: `~/datasets/g1_insulation_twin/slide_in/episode_XXXX/`, `.../seat_press/...` (root: `paths.data_root_twin`). After each saved episode the recorder moves on to the next phase; the overlay shows which one is next. `--task-name <name>` records a single phase only.
- **Only in `live`.** The data must come from the real robot. (`--sim-camera` records the twin's camera instead and allows `edit` mode: for testing only.)
- **Thrown-away episodes** (BACK or `discard`) are moved to `<data_root>/_discarded/`, never deleted.
- The walk between the two phases is **not** recorded: ACT only learns arm motion, so do the walk the same way every time.

The step-by-step protocol for an operator and a helper (floor marks, order of presses, how many trials): [DEMO_SCRIPT.md](DEMO_SCRIPT.md).

Convert each phase into its own LeRobot dataset. The upstream converter merges **every** folder under the data root, so give each phase a root of its own first, and set `task.name` in `configs/task.yaml` to the phase name (the wrapper looks for `<root>/<task.name>/`):

```bash
conda activate unitree_lerobot
mkdir -p ~/datasets/twin_seat_press && cp -r ~/datasets/g1_insulation_twin/seat_press ~/datasets/twin_seat_press/
# configs/task.yaml:  task.name: seat_press
DATA_ROOT=~/datasets/twin_seat_press REPO_ID=<hf-user>/G1_Inspire_seat_press scripts/convert_and_push.sh --no-push
```
(The wrapper refuses to run if other folders, such as `slide_in/` or `_discarded/`, sit next to the phase folder.) The result is a 26-D state and action (14 arm joints + 12 hand values) and one 480×640 head-camera stream, robot type `Unitree_G1_Inspire_HeadCam`.

## 6. Replay baseline

`play <episode dir>` replays the recorded arm motion open-loop (no camera, no learning). We use it as the baseline to compare the learned policy against, and as a backup demo:

```
edit                                                        # dry run on the twin first
play ~/datasets/g1_insulation_twin/seat_press/episode_0003
live
play ~/datasets/g1_insulation_twin/seat_press/episode_0003  # real robot; BACK stops
```

## 7. Safety (built into `digital_twin.py`)

- Nothing is ever sent without `--send-real`, and the arms only follow after you type `live`.
- On `live` the command weight ramps from 0 to 1 over 2 s while holding the real pose; on `stop` / `q` / Ctrl+C the arms glide back to their start pose and the weight ramps back to 0.
- Each joint target moves at most `--max-speed` rad/s (default 0.6, max 2.0) and stays 0.05 rad inside the joint limits. Gravity feed-forward comes from the model, like xr_teleoperate.
- The twin's arms collide with the table, the batt, the robot's own torso and legs, and the other arm, so a pose that would hit something cannot be reached in the twin.
- **FAULT:** if a real joint lags its target by more than 0.4 rad for 0.3 s (blocked or overloaded), the target is reset to where the arm is and stops following. Type `live` to resume or `stop`.
- Robot state older than 0.25 s: targets frozen. Older than 1 s: stops publishing.
- Walking: every velocity command expires after 0.5 s, so the robot stops by itself if the program dies. Default 0.2 m/s and 0.4 rad/s (`--walk-speed` max 0.4, `--turn-speed` max 0.8). Walking switches off on stale state or a tilt over 12°, and forward is blocked when the twin's toes reach the virtual table.
- The status line shows the hottest motor. Pause when it passes ~85 °C (on our robot the waist motors ran 75-81 °C just standing).

## 8. Testing without the robot

The twin waits for `rt/lowstate` and exits after 5 s without it, so it needs a robot, or a fake one that publishes `rt/lowstate` on another DDS domain (`--domain 2 --iface lo`). We tested live / stop / fault / stale-state, walking, recording and replay that way with a small fake publisher; on the real robot we tested the read-only mirror (difference 0.00 rad). Useful test flags: `--sim-camera` (record the twin's camera), `--no-viewer --duration <s>`.

## 9. Troubleshooting

| Problem | Fix |
|---|---|
| `no rt/lowstate within 5 s` | robot on? cable in? `nmcli con up g1-robot`; `robot.network_interface` correct? |
| `No controller found` | plug it in; `ls /dev/input/js*` must list it |
| `live` refused: arms touch something | `--stand-back` does not match where the robot really stands; restart with the right value, or move the real arms first |
| `live` refused: robot tilted / state old | robot not standing still, or the network is dropping packets |
| `walk` refused: FSM is not 500/501 | put the robot into Unitree's balance / walking mode with the remote first |
| Arms stop with FAULT | something blocks the arm (table, batt, cable). Clear it, then `live` |
| Wrong hand opens | left/right hand ports swapped on PC2: see [ROBOT.md](ROBOT.md) |
| `camera server on 192.168.123.164 not reachable` (with `--record`) | camera server on PC2 not running: `scripts/robot_services.sh status` / `start` |
| `no camera frame: frame skipped` while recording | camera server overloaded or the cable to the D435i is loose; check `~/teleimager_v2.log` on PC2 |
