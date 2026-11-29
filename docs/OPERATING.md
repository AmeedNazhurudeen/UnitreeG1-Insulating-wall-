# Operating procedures

Commands are run from the toolkit folder with `conda activate tv`.

## Before every session

| Check | How |
|---|---|
| Laptop cable plugged into the robot | `ip -br addr show enp8s0` shows `UP` and `192.168.123.2/24` |
| Camera server running on the robot PC | started by you on the robot PC (port 60000). Needed again after every robot-PC reboot |
| Inspire hand service running on the robot PC | `sudo ./inspire_g1 --network eth0`, also needed after every reboot |
| Robot standing, area clear, **remote in your hand** | |
| Robot in Regular mode (501) | `tools/check_mode.py`, or let `launch_teleop.sh` do it |

## Record episodes

```bash
scripts/launch_teleop.sh --record       # preflight, then starts the teleop
```
On the Quest: open `https://<laptop-ip>:8012`, tap **Enter VR**, wake both controllers.

```bash
tools/teleop_ctl.py start               # arms and hands now follow the controllers
tools/teleop_ctl.py record              # episode starts
tools/teleop_ctl.py record              # episode saved
tools/teleop_ctl.py stop                # shut down (saves a running episode first)
```
Controller input: index trigger bends the hand, thumb rotation is held. The robot does not walk.
If `start` is sent but the arms stay still, the Quest has sent no controller data yet: check that
you are in VR and both controllers are awake (the teleop log warns `START set but no valid controller data`).

After recording, label each episode (success / failure, scenario) with the labeler; the dataset
tools only use episodes labeled success + keep + train-eligible.

## Make the LeRobot datasets

```bash
tools/checksums.py make   <recordings> <manifest>             # once, before anything else
tools/select_episodes.py  --scenarios S0,S1 --out <staging>/push/slide_seat_push
tools/select_episodes.py  --scenarios S2 --out <staging>/pull/slide_seat_pull \
    --goal "Pull the insulation back to the cavity and fit it"
scripts/convert_dataset.sh <staging>/push local/g1_insulation_push
scripts/convert_dataset.sh <staging>/pull local/g1_insulation_pull
$G1_LEROBOT_PYTHON tools/verify_dataset.py local/g1_insulation_push <staging>/push/slide_seat_push/<first episode>
tools/checksums.py verify <recordings> <manifest>             # originals untouched
```
Keep push and pull as separate datasets: ACT has no task input, so mixing two motions makes it average them.

## Train and check a policy

Training uses `unitree_lerobot`'s `lerobot_train.py` in the LeRobot environment
(about 0.12 s/step at batch 4 on the RTX 4060). Then:

```bash
scripts/offline_eval.sh <run>/checkpoints/last/pretrained_model local/g1_insulation_push   # plot in results/
$G1_LEROBOT_PYTHON tools/benchmark_inference.py <run>/checkpoints/last/pretrained_model     # must be < 33 ms
```

## Keeping `xr_teleoperate` in sync

`tools/overlay.py status` shows whether `xr_teleoperate` holds our versions of the files in
`teleop_overlay/`; `tools/overlay.py apply` copies them in (for example on a fresh clone).
