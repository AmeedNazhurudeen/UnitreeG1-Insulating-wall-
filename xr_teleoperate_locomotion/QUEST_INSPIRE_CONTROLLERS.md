# Local Quest controller mode for G1 + Inspire DFX/DFQ

This checkout adds `--input-mode controller --ee inspire_dfx` for G1_29.
The real-robot path requires `--motion` (G1 Regular mode). Existing hand-input
and other end-effector paths remain available.

- Each tracked controller drives the corresponding arm's existing IK.
- Each index trigger bends that hand's five finger-bend joints: released =
  open, fully pressed = closed. Finger commands are limited to 0.5 normalized
  units per second, starting from the measured hand state.
- Left and right are exchanged (`SWAP_HANDS = True` in
  `teleop/robot_control/inspire_controller_input.py`): on our robot the right trigger moved the
  left hand. Set it to `False` if yours is the right way round.
- Thumb rotation/opposition stays at its initial measured position. This is
  a simple close/open mapping, not a calibrated grasp or force controller.
- Joystick locomotion is disabled in this Inspire controller mode. Holding the right A and B buttons together for 1.5 s (`QUIT_HOLD_SEC`), or terminal `q`, exits and
  starts the arm-return sequence. A single A press no longer quits (stray presses used to drop the arms).
  Neither is an emergency stop.
- No finger commands are published before terminal `r`. After starting, the
  arms retain their last commanded joint target and finger publishing pauses
  if complete controller frames stop arriving for 0.5 seconds. Tracking recovery
  automatically resumes following; this behavior is not a physical emergency stop.
- Recording includes the measured and commanded six hand channels per side.

Keep the robot supported and supervised, with a physical stop available. Do not
run a movement trial while charging. The camera and Inspire services on PC2
must already be running. Laptop Ethernet is `enp8s0`, with `192.168.123.2/24`;
remove the unrelated `192.168.3.5/24` address if it returns.

## Launch from a prepared laptop terminal

```bash
conda activate tv
unset PYTHONPATH
export PYTHONNOUSERSITE=1
export XR_TELEOP_CERT="$HOME/.config/xr_teleoperate/cert.pem"
export XR_TELEOP_KEY="$HOME/.config/xr_teleoperate/key.pem"
adb -d reverse tcp:8012 tcp:8012
cd /mnt/LinuxStorage/Robotics/CTRL-Hackathon/g1-world-deps/xr_teleoperate/teleop
python teleop_hand_and_arm.py --arm G1_29 --ee inspire_dfx --input-mode controller --display-mode immersive --img-server-ip 192.168.123.164 --network-interface enp8s0 --motion
```

Open `https://localhost:8012/?ws=wss://localhost:8012` in Meta Quest Browser,
hold both controllers and enter VR. Confirm the live camera view, release the
triggers, hold the controllers comfortably in front, then press terminal `r`.
Start with small arm movements, then test each trigger briefly without an object.
Verify physical left/right hand identity before grasping anything.

## Verification

Synthetic tests do not initialize DDS or send commands. From the repository root:

```bash
python -m unittest discover -s teleop/tests -p 'test_inspire_controller_input.py' -v
```

The eight tests cover complete and malformed controller frames, freshness,
trigger direction, independent commands, the hand swap, preserved thumb rotation, rate limits,
and withholding commands before start or on stale input. USB pose and trigger
input were verified interactively; the new hand mapping and physical robot
behavior still require a supervised hardware trial.

The controller validation/freshness change is inside the `teleop/televuer`
submodule. Preserve that local submodule diff together with the root changes
when copying or committing this feature.
