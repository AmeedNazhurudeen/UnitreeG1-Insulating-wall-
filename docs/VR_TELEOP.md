# VR teleoperation (Meta Quest 3): simulation and real robot

> For the game-controller route (no headset) see [GAMEPAD_TWIN.md](GAMEPAD_TWIN.md). That is what we used for the final demos, because VR teleop on the real robot was not reliable enough for us (tracking drops, see section 3).

Collect teleoperated demonstrations of the insulation task with a Meta Quest 3, first in MuJoCo (practice, and a first dataset), then on the real G1. The two have **separate scripts** and write the **same episode format**, so conversion, training and evaluation are identical.

| | Simulation | Real robot |
|---|---|---|
| Teleop + record | `scripts/teleop_record_sim.sh` | `scripts/teleop_record.sh` |
| Convert to LeRobot | `scripts/convert_and_push_sim.sh` | `scripts/convert_and_push.sh` |
| Episodes land in | `paths.data_root_sim` (`~/datasets/g1_insulation_sim`) | `paths.data_root` (`~/datasets/g1_insulation`) |
| Needs the robot | no | yes (supervised) |

Sim and real data live in separate roots on purpose: the converter ingests every task folder under a root, so mixing them would silently merge sim and real demos. Everything is configured in [`configs/task.yaml`](../configs/task.yaml).

```
Quest 3 hands ──► televuer ──► arm IK + hand retargeting ──► robot (sim or real)
                                                               │  every 1/30 s: head camera image,
                                                               │  arm + hand joints, commanded joints
                                                               ▼
                                          episode_XXXX/data.json + colors/   (xr_teleoperate format)
                                                               ▼
                           convert → LeRobot dataset → train ACT → evaluate → score fill quality
```

## 0. One-time setup (laptop)

Follow [`SETUP.md`](SETUP.md) sections 1-4 first. They install the `tv` env with MuJoCo, the robot models for the sim, and our two patches (both matter here: the tracking guard for real teleop, and the single-head-camera robot type for converting the episodes). Check that both patches are applied:

```bash
git -C ~/Documents/xr_teleoperate diff --stat      # teleop/teleop_hand_and_arm.py changed
git -C ~/Documents/unitree_lerobot diff --stat     # make_robot.py, constants.py changed
```

The headset part:

```bash
sudo ufw allow 8012          # the Quest connects to the laptop on port 8012
```

**Quest network.** The Quest must reach `https://<laptop-ip>:8012`. The laptop's wired port is on the robot's LAN (192.168.123.x), which has no Wi-Fi, and eduroam isolates clients. Pick one:
- Laptop hotspot (the laptop then leaves eduroam/VPN): `nmcli dev wifi hotspot ifname <wifi-iface> ssid g1quest password '<choose-a-password>'` (find `<wifi-iface>` with `nmcli dev`); the laptop is `10.42.0.1`.
- A travel router: laptop and Quest both join it, the robot stays on the wired LAN.

**Certificate.** WebXR only works over HTTPS, so the laptop needs a certificate in `~/.config/xr_teleoperate/` (`cert.pem` + `key.pem`). For Quest / PICO a self-signed one is enough:
```bash
mkdir -p ~/.config/xr_teleoperate && cd ~/.config/xr_teleoperate
openssl req -x509 -nodes -days 365 -newkey rsa:2048 -keyout key.pem -out cert.pem -subj "/CN=g1-teleop"
```
(Apple Vision Pro needs a root CA plus a server certificate with the laptop IP in its SAN: see the xr_teleoperate README, "televuer" section.) The first time, open `https://<laptop-ip>:8012/?ws=wss://<laptop-ip>:8012` in the Quest browser, choose *Advanced → proceed*, then reload.

## 1. The demonstration, and what the scene looks like

One demo = **grasp the batt with both palms → carry → place in the bay → press flush with both palms → arms back to rest.** Keep everything else identical every time: start pose, batt spot, squeeze, carry height, press order.

The sim uses your measured scene unchanged (`scene:` in `configs/task.yaml`): two stacked elements, top rim at 81 cm and lower rim at 68.2 cm, each 61.8 × 131 cm outside and 51.8 × 121 cm clear inside, 11.7 cm deep. The batt is cut to the clear inside, **121 × 51.8 × 11.7 cm**. In the default task (`--task pickplace`) it stands **outside the bay**, on its short end on the floor, **centred in front of the robot** (so both palms reach its ends and the head camera sees it), and the robot starts 30 cm back from the table. Pick the batt up first, then step up to the table with `f` while holding it (it is in the way otherwise). The position (`pickplace:` in the same file) is a guess from the event photos. `--task press` starts with the batt already lying in the bay.

**The batt in the sim:** the standing batt is **rigid**: a soft one slumps flat within seconds in the sim and runs about 22× slower than real time. The soft batt (deforms when pressed) exists only for `--task press --batt soft`, and runs about 4.6× slower than real time, so it is for looking, not for teleoperating.

**Reach (from the earlier reach study):** with the robot's toes at the table edge, two palms reach about 18 cm into the 51.8 cm bay and about ±50 cm along its 121 cm length, so a full-size batt cannot be pressed everywhere from one spot. Moving a little, or pushing the batt across, will be part of the demonstrations.

Scope, in order: **must** = a human places the batt loosely and the robot presses it flush; **target** = the robot also picks, carries and places; **skip** = perception, VLA, RL, walking. If teleop grasping is not reliable within about 30 minutes, record press-only demos.

## 2. Simulation

Practice here before touching the robot. Nothing in this section talks to the real robot or to DDS.

```bash
conda activate tv
cd ~/Documents/g1-insulation

scripts/teleop_record_sim.sh --no-record            # practice: pick, place, press (no files written)
scripts/teleop_record_sim.sh                         # record demos to ~/datasets/g1_insulation_sim/insulate_bay/
scripts/teleop_record_sim.sh --task press            # variant: the batt already lies in the bay, press only
scripts/teleop_record_sim.sh --no-viewer             # no desktop window (the headset view is unaffected)
scripts/teleop_record_sim.sh --task press --stand-back 0.10   # stand further from the table: the camera sees more of the bay, but the palms reach less far into it (18 cm at 0, 8 cm at 10 cm, 0 at 20 cm)
```

1. Run the script. It prints `Quest: open https://<laptop-ip>:8012`.
2. In the Quest browser open that address (it ends in `?ws=wss://<ip>:8012`; without that part you only see an empty grid), tap **Virtual Reality**, allow hand tracking. You now see the sim robot's head camera.
3. Hold a controller in each hand (hand tracking off for this mode).
4. In the laptop terminal: **`r`** = start (the arms move to the ready pose, then follow the sticks). **`f`** / **`b`** = step 5 cm towards / away from the table (the sticks can walk and turn too, see the table below). **`s`** = start recording; **`s`** again = stop and save. The scene resets automatically after every save (**`x`** resets it by hand). **`q`** = quit.

**Controls (Quest controllers; the default in the sim).** The headset shows the robot's camera plus a small overlay (each arm's layer, hand pose, grip %, speed, REC). Your head pose is not used. The same layout on both controllers:

| Input | Does |
|---|---|
| **Stick** (base layer) | up/down: hand up / down. left/right: **elbow** out / in (the hand stays put). Small push = slow (expo curve) |
| **Stick click** | toggles that arm between the **base** and **reach** layers |
| **Stick** (reach layer) | up/down: hand **forward / back**. left/right: hand **sideways** |
| **Grip held** (R1 / L1) = orient layer | stick up/down: palm **pitch** (fingers up / down). left/right: palm **yaw**. **A / X** rolls the palm down, **B / Y** rolls it back |
| **Trigger** (R2 / L2) | close that hand (analog) |
| **A** (right), no grip | speed up one step (x0.25, 0.5, 1, 1.5, 2) for all arm and walking motion |
| **X** (left), no grip | slow down one step |
| **Both grips** held, nothing else touched, 1 s | both hands glide back to the ready pose (also resets palm angles and layers) |
| Hold **B** (right) + **left stick** | walk: up/down forward / back, left/right sideways. The left arm does not move meanwhile |
| Hold **Y** (left) + **right stick** | turn left / right. The right arm does not move meanwhile |

- Palm angles: roll 0 = palms facing each other, about 90 degrees = palm down; pitch and yaw tilt the fingers.
- After start the hands rise close to the body, then glide to a ready pose in front of the chest (they cannot swing straight from hanging to the front: the forearms would hit the table).
- Over the table: the elbows stay above the rim, a hand cannot go lower than just above the rim, and a hand below the rim stops at the table's face.
- Holding the grip with B / Y means wrist roll, so roll never walks the robot by accident.
- **Everything is yours to change** in `configs/task.yaml` under `controls:`: speeds, speed steps, stick dead zone and curve, invert up/down or left/right, which action each stick axis does in each layer (`layers:`), palm angle limits, the ready pose, the hold time of the ready gesture, and the overlay on/off.
- Hand tracking instead (your fingers drive the robot's fingers): `scripts/teleop_record_sim.sh --input-mode hand`.
- Walking and turning are not recorded in the dataset (only arm and hand joints), as in xr_teleoperate's hand-tracking data. The overlay is drawn only on what the headset sees, never on the recorded images.

The batt is rigid by default so the sim runs in real time. `--batt soft` (with `--task press`) uses the soft FEM batt, which runs about 4.6× slower than real time: fine for looking at how wool compresses, too slow to teleoperate.

**No headset: scripted press demos (real data, physics only).** The robot seats a loosely placed batt (random offset of a few mm, dropped from up to 2.5 cm) and presses it flush with both palms. It prints how flush the batt ends up against the rim.

```bash
conda activate tv
scripts/scripted_record_sim.sh --episodes 3                 # soft batt: ~2 min per episode
scripts/scripted_record_sim.sh --episodes 50 --batt rigid   # fast (~5 s each), but a rigid batt is flush by construction
conda activate unitree_lerobot
scripts/convert_and_push_sim.sh --press                     # -> dataset.hf_repo_id_sim_press, local only
```

This does **not** pick or carry the batt. With the full 121 × 51.8 × 11.7 cm batt that is not possible from one standing spot: the palms reach only about 18 cm into the 51.8 cm bay, so the batt's centre of mass ends up well past where the hands can hold it. Picking and placing needs a person with the headset (who may find a push or slide strategy), or a shorter batt. The scripted demos go to their own folder (`paths.data_root_sim_press`), so they never mix with teleop demos.

**No headset, and just testing the plumbing? A synthetic operator:**

```bash
scripts/teleop_record_sim.sh --fake-tele --episodes 3 --episode-seconds 6
```

This records episodes from a scripted "operator" (wrists wander, hands open and close). It checks the plumbing, not the task, so do not train a real policy on it.

Then convert and, optionally, train:

```bash
conda activate unitree_lerobot
scripts/convert_and_push_sim.sh                      # local only; add --push to upload to dataset.hf_repo_id_sim
scripts/train_act.sh --repo-id slolla1/G1_Inspire_InsulateBay_sim --steps=2000 --batch_size=4   # quick check; add --output_dir=... to keep it separate
```

## 3. Real robot

**Never command the robot unless someone supervises it with the e-stop in reach** (the G1 hangs from a gantry hoist; mind the cable, and keep the hands clear the first time a hand driver starts: one hand still stores a "fingers closed" target).

### 3.1 Robot prepared (done 28 Nov; nothing moves during these steps)

| What | State |
|---|---|
| Camera server | teleimager **v2.0.8** in a new conda env `teleimager_v2` on PC2 (the old v1.5.0 env and `~/teleimager` are untouched). Head camera: RealSense D435i, monocular 640×480 at 30 fps, over ZMQ (port 55555). Config: `robot/teleimager_server.yaml` in this repo, installed as `~/.config/teleimager/teleimager_server.yaml` |
| WebRTC | **off** on purpose. With it on, the Quest would fetch the video straight from the robot (192.168.123.164), but the Quest is on the laptop's hotspot and cannot reach the robot's network. With ZMQ only, the laptop relays the frames to the Quest |
| Extra packages installed offline in `teleimager_v2` | PyTurboJPEG **1.8.3** (2.x needs libjpeg-turbo 3, the robot has 2.x), logging_mp 0.2.5, psutil |
| Inspire hands | Unitree's DFX service (`~/DFX_inspire_service`, binary `inspire_g1`, needs sudo for the serial ports) publishes `rt/inspire/state` and listens on `rt/inspire/cmd`. Both hands read open (about 1.0). It only moves a finger when teleop sends a command |
| Clock | was 1970, set to the correct time (no network time on the robot: set it again if the robot reboots) |

**Left/right hands are unverified.** The service assumes `/dev/ttyUSB1` = right hand and `/dev/ttyUSB2` = left (the source says to swap them in `inspire_g1.cpp` if reversed). The first time teleop runs, watch which hand opens and closes when you move yours; if they are crossed, stop and swap the two ports in `inspire_g1.cpp` on PC2, then rebuild the service.

If the robot reboots, restart the two services (both are read-only until teleop sends commands):
```bash
scripts/robot_services.sh status      # ports 60000 / 55555 listening, inspire_g1 running?
scripts/robot_services.sh start       # asks for the robot password twice (ssh, then sudo)
scripts/robot_services.sh stop
```

### 3.2 Each session

1. Cable to the G1, then on the laptop:
```bash
cd ~/Documents/g1-insulation
scripts/setup_network.sh enp12s0          # static 192.168.123.2, once per boot
ping 192.168.123.164
scripts/robot_services.sh status          # start them if not running
nmcli con up Hotspot                      # Wi-Fi for the Quest (the laptop leaves eduroam / the VPN)
sudo ufw allow 8012                       # once
```
2. Practise with the robot, no recording (**the real arms move once you press `r`**):
```bash
conda activate tv
scripts/teleop_record.sh --no-record
```
3. Record:
```bash
scripts/teleop_record.sh                  # r = follow your hands, s = start/stop+save an episode, q = quit
```

Quest: open `https://10.42.0.1:8012/?ws=wss://10.42.0.1:8012` (the part after `?ws=` is required), accept the warning, tap Virtual Reality, allow hand tracking. Keep your head still and face forward.

**Operator procedure (real robot, hand tracking; differs from the sim):**
1. Controllers down, hand tracking on. The real teleop ignores the controllers (upstream allows only hand tracking with the Inspire hands).
2. **Before `r`, match the robot's start pose:** stand straight, arms hanging relaxed at your sides, like the robot's arms. Otherwise the robot jumps to wherever your hands are when `r` is pressed (upstream README, step 7).
3. A helper presses `r` in the laptop terminal (the real teleop does not auto-start). Then raise your arms slowly.
4. Keep the headset on. Lifting it breaks tracking; with our tracking guard the robot then holds still and the terminal says `XR tracking lost or invalid`. Put it back on, hands in view, and it continues.

**Safety.** Someone at the e-stop; keep the hoist cable clear of the arms; start with your hands low and relaxed, then press `r`. On quit (`q`), the teleop sends the arms back to their home pose, so keep that space clear. The hands go to open when teleop starts. There is no walking in this mode (hand tracking only).

Before recording, check on the real robot: reach (the batt spot, and the near and far edge of the bay: if any feels at the arm's limit, move the batt or plan a step), squeeze force (too hard squashes the wool, too light slips) and the upright-to-flat motion while carrying.

Stone wool irritates skin and lungs: gloves, long sleeves, mask, glasses. Keep fibres out of the hand joints and wipe the camera lens between runs.

## 4. Recording about 50 good demos

Per episode: arms in the start pose, batt on its marked spot → **`r`** once per session, then **`s`** → grasp, lift, carry over the bay, lower slowly, release → press with both palms (long edges, then the centre) → arms back to the start pose → **`s`** to save.

- Be smooth, slow and consistent: ACT copies you exactly.
- Delete bad episodes straight away (batt slipped or got squashed, operator hesitated): remove the `episode_XXXX` folder, then re-run the converter, which renumbers.
- Look at a few episodes before recording many: `ls <root>/insulate_bay/episode_0000/colors | head`, open an image, check the head camera sees the batt and the bay.

## 5. Convert, check, train

```bash
conda activate unitree_lerobot
scripts/convert_and_push.sh --no-push        # real data; refuses to overwrite an existing dataset without --overwrite
scripts/convert_and_push.sh                  # same, and push to dataset.hf_repo_id (confirm the account/org first)
scripts/train_act.sh                         # settings from configs/task.yaml (train.*)
scripts/eval_offline.sh outputs/train/<job>  # replays a recorded episode through the policy; never moves the robot
```

The converter produces a 26-dimensional state and action (14 arm joints + 12 hand values, hands normalised 0 = closed, 1 = open) and one image stream, `observation.images.cam_left_high` (the head camera, 640×480).

## 6. What was tested (28 Nov 2026)

| Step | Status |
|---|---|
| `scripted_record_sim.sh`: soft and rigid, episodes recorded, convert + ACT 20 steps | tested (soft batt ends 1.3 mm below the rim) |
| `teleop_record_sim.sh` with `--fake-tele`: records episodes, scene resets | tested |
| Quest server starts on 8012 and serves the page while the sim runs | tested |
| Convert sim episodes → LeRobot dataset (26-dim, 1 camera), train ACT 30 steps | tested |
| Quest hand tracking driving the sim; grasp and carry physics with Inspire hands | **not tested** (needs a headset); the pickup spot and finger friction may need tuning |
| Real robot: camera server v2.0.8 (frames reach the laptop), Inspire service (state arrives over DDS), clock | tested, nothing moved |
| Real robot: `teleop_record.sh` itself (arms and hands moving), left/right hand mapping | **not tested** (it moves the robot) |

## Troubleshooting

- **`HEADSET DISCONNECTED` in the sim terminal, or the robot stops responding:** the Quest dropped the connection (it sleeps when taken off or when its proximity sensor sees no head, the Wi-Fi dropped, or the page closed). The sim freezes the inputs to zero and keeps running. In the Quest browser reload the page (same URL, with `?ws=wss://...`) and tap Virtual Reality again. Controller mode starts by itself when data arrives, so you never need the keyboard with the headset on (`--no-auto-start` to press `r` yourself). The `protocol.resume_writing() failed` / `AssertionError` lines are harmless noise from the web server.
- **Empty grid in the headset:** you opened `https://<ip>:8012` without `/?ws=wss://<ip>:8012`; the page then looks for the websocket on the Quest itself. Use the full URL the script prints.
- **Quest cannot open the page:** `sudo ufw allow 8012`; the Quest and laptop must be on the same network; accept the certificate warning.
- **`Feature mismatch ... cam_right_high`** while converting: the patch in section 0 is not applied, or `robot.ee` maps to `Unitree_G1_Inspire` instead of `Unitree_G1_Inspire_HeadCam`.
- **Sim window crashes with a GLib/GSettings error:** `export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas`.
- **`warning: the sim runs Nx slower than real time`:** use `--batt rigid`, `--no-viewer`, or a lower `robot.frequency`.
- **Keys do nothing:** run from a real terminal (the key listener needs a TTY, so not through a pipe or `nohup`).
