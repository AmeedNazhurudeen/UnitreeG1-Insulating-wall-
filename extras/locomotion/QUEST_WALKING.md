# Optional Quest walking — isolated copy, not hardware validated

The working original ../xr_teleoperate is unchanged. This folder is a filesystem
copy of its current local state, including hand-swap, quit-combination and arm
speed settings. Git metadata was excluded to avoid submodule links back into the
original. ORIGINAL_CHECKSUMS.json contains source file hashes at copy time.

## Changes and limits

- teleop/teleop_hand_and_arm.py: --enable-locomotion opt-in, integration of the
  independent walking watchdog, stop on exit and locomotion recording metadata.
- New teleop/robot_control/quest_locomotion.py: input gating and SetVelocity RPCs.
- New input-only preview, isolated launcher and synthetic tests.
- robot_arm.py: timestamped received joint/IMU snapshots for recording only.
- episode_writer.py: persist a separate locomotion metadata block per sample.
- No arm IK/control-law, hand mapping, robot-service, firmware or installed
  environment changes. No height/crouch controls. Legacy arm/hand fields remain;
  additional walking/body metadata is described below.
- Existing physical-remote lockout is NOT diagnosed or fixed by this feature.
  Alternative SDK locomotion may encounter the same firmware/mode restriction.

Walking is OFF unless --enable-locomotion is specified. The flag is accepted only
for real G1_29 Inspire controller mode with --motion. No mode switches, damping,
stand-up, balance, height or torque-mode commands are sent by the new module.
Its client is created without sending velocity commands until actual input is
enabled. When inactive, it does not repeatedly send zero velocities that would
otherwise continuously override other command sources.

## Controls

After r enables arm following:

1. Release the side grips (the middle-finger grip controls, not index triggers).
2. Center both thumbsticks and hold BOTH side grips fully (>=0.8).
3. While holding both grips: left stick forward/back/left/right requests walking;
   right stick left/right requests turning. Right stick up/down does nothing.
4. Release either grip OR center sticks to request zero velocity. Arms and hands
   still follow the Quest; releasing grips is not an arm pause or emergency stop.
5. After lost input/disconnection, release and center/re-engage before walking.

Dead zone 0.2; combined translation cap 0.05 m/s; yaw cap 0.15 rad/s. Signs match
the upstream joystick mapping but must be checked on hardware away from objects.
A nonzero joystick when grips first engage cannot start movement: neutral input
must be seen first. Fresh controller events AND main-loop updates are required
within 0.2 s. An independent worker checks at about 20 Hz and sends short-duration
0.25 s velocity requests. API timeout is 0.1 s. An RPC error latches walking off
until restart and retries stop requests.

These are software stop requests, not guaranteed physical stopping times. RPC
timeout may mean a request was delivered without its reply. Duration expiry and
firmware behavior require a supervised hardware check. Physical stop must remain
available. Process kill, transport failure or unsupported firmware cannot be
made safe solely by a Python watchdog.

Walking is ALLOWED while recording when --enable-locomotion is present. Starting
or saving an episode with s does not stop walking or arm following. Release side
grips to request walking stop; use the physical stop when needed. Starting a
recording does not require re-engaging grips or neutral sticks if already walking.
The release/neutral-start checks still apply when initially enabling walking and
following loss of input. Do not assume a helper can enter because recording ended.

Each row adds a locomotion block with laptop monotonic timestamps, requested
[vx, vy, yaw] (m/s, m/s, rad/s), watchdog target, completed RPC events since the
previous sample, current in-flight RPC if any, API results/errors and fault state.
RPC events contain submission/completion times, unique session IDs and the
requested duration. A bounded history marks truncation if events overflow.
No new RPC is needed when idle at zero; absence of an event is not a missing
sample. An in-flight or timed-out command is not claimed as acknowledged.
Results completing after the last recorded row may not be present in that episode.

states.body contains timestamped received motor qpos/qvel (35 indices in SDK
wire order), robot tick raw, mode and IMU quaternion/gyro/acceleration/rpy.
The robot tick is stored as a raw counter, not assumed synchronized wall time.
actions.body.velocity contains the requested velocity vector with an explicit
velocity_order; it is NOT placed into qpos as if it were joint angles. The full
locomotion block additionally preserves sent request/results and measured_body.
Physical base velocity and world position are NOT available from this LowState
subscription: measured_base_velocity stays null. These measurements do not
prove that a requested walking speed was physically achieved.

Existing ACT converters do NOT automatically include these added body actions
or respect their timing. Conversion, training features and deployment must be
extended to include the three walking actions explicitly before training a
walking policy. Until then, keep this walking dataset separate from arm-only
recordings. Camera capture-time synchronization is unchanged from the original.
The added timestamps are laptop receive/submission times, not capture timestamps.

## Prepare laptop terminal

Stop existing test servers before opening another on port 8012. Exiting a real
teleoperation launcher with q can return arms home; follow the supported setup
and ensure clearance first. Do not blindly kill a running robot controller.

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate tv
unset PYTHONPATH
export PYTHONNOUSERSITE=1
export XR_TELEOP_CERT="$HOME/.config/xr_teleoperate/cert.pem"
export XR_TELEOP_KEY="$HOME/.config/xr_teleoperate/key.pem"
cd /mnt/LinuxStorage/Robotics/CTRL-Hackathon/g1-world-deps/xr_teleoperate_locomotion
```

Robot-free tests (no DDS initialization):

```bash
python -B tools/run_offline_tests.py
```

Input-only preview (no robot commands, no camera needed; robot may remain off):

```bash
python -B check_quest_walking.py
```

Quest Browser URL: https://10.42.0.1:8012/?ws=wss://10.42.0.1:8012
Enter VR, release grips, then hold both grips with centered sticks. Test each
axis and release. Terminal shows preview velocities only. Ctrl+C stops preview.
Any SSL assertion/tracking problem should be resolved before a hardware trial.

## Hardware command — run yourself only after input checks

This starts real arm control during initialization, before r. Use the supervised
supported G1 setup, off charger, with the physical stop ready. Confirm Regular
mode and physical-remote operation before launch, then test in open space away
from the bench. The existing remote conflict may still be present. Do not have
two people simultaneously command walking through different sources.

Camera and Inspire services must already be running as for the working original.

```bash
python -B run_locomotion.py \
  --arm G1_29 --ee inspire_dfx --input-mode controller \
  --display-mode immersive --img-server-ip 192.168.123.164 \
  --network-interface enp8s0 --motion --enable-locomotion
```

No --record is used for the first hardware walking test. Test release-to-stop,
all direction signs and tracking-loss handling in open space before approaching
the bench. Do not perform a deliberate disconnect trial without robot supervision
and physical stop readiness. q / held right A+B retain the working launcher's exit
behavior, which can move arms home; neither is an emergency stop.

Without --enable-locomotion, this copy retains disabled Quest walking in the
Inspire mode. The earlier recording copy remains separate and is not modified.

## Validation scope

Synthetic tests verify deadman/neutral gating, caps and directions, invalid input,
walking-record payloads, stale controller/main-loop stops, API failure latching, idle
non-interference and exit stop requests. They also retain the original controller
input tests. They do not prove real walking, API compatibility or stopping distance.


## Recording walking plus manipulation

After the open-space walking/stop checks, use a NEW dataset root for this schema:

```bash
python -B run_locomotion.py \
  --arm G1_29 --ee inspire_dfx --input-mode controller \
  --display-mode immersive --img-server-ip 192.168.123.164 \
  --network-interface enp8s0 --motion --enable-locomotion \
  --record --headless \
  --task-dir /mnt/LinuxStorage/Robotics/CTRL-Hackathon/datasets/insulation_locomotion_v1 \
  --task-name approach_slide_seat \
  --task-goal "Approach the bench, slide and seat insulation, then retract"
```

Arm control initializes before r. r enables following; release/neutral/both-grip
checks enable joystick walking. s starts/stops recording without stopping walking.
Stop requests and physical clearance must be verified before approaching the bench.
Label the new task folder using the scenario labeler with its path changed to
`datasets/insulation_locomotion_v1/approach_slide_seat`. Document approach distance
and starting stance in session notes and preserve the raw data and labels CSV.
