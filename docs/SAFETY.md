# Safety

The robot is a free-standing humanoid. The toolkit adds checks, but **none of it is an emergency stop**.

## Emergency stops, in order

1. **The robot's remote:** damping / e-stop combination from the G1 manual. Hold the remote whenever the teleop is on.
2. **Unplug the LAN cable.** This stopped the robot when nothing else did.
3. `scripts/kill_teleop.sh`: kills the teleop and sends zero velocity for ~3 s. It is a software step only; it skips the arms' graceful release and loses an unsaved episode.

## Rules the tools enforce

- **Regular mode (501) only.** `launch_teleop.sh` reads the mode first. It switches Running (802) to 501 automatically and refuses every other mode, so it can never try to stand up a fallen or damped robot.
- **Tracking is never started automatically.** `launch_teleop.sh` stops at "ready"; `teleop_ctl.py start` is a separate, deliberate step.
- **Recordings are only read.** Dataset tools work on copies, refuse to overwrite, and `checksums.py` proves nothing changed.
- **The robot does not walk.** The original teleop sends no walking commands with Inspire controllers.

## What happened (so the next person knows)

| Event | What we know |
|---|---|
| Robot fell while walking with the opt-in Quest locomotion | the Quest connection had just dropped; cause not established |
| Robot walked forward on its own, also after the teleop was killed and with the walking code absent | the robot was found in **802 (Running)**, not 501. After switching to 501 the same code ran with no forward motion. **Likely cause, not proven.** Unplugging the LAN stopped it, which suggests the source reached the robot over that cable |
| `kill -9` of the teleop | leaves the arm controller engaged in its last pose; prefer `teleop_ctl.py stop` unless it is urgent |

Because the 802 explanation is unproven: keep the remote in hand, check the mode before every session,
and treat any unexplained motion as a reason to stop and unplug.

## Before trusting a trained policy on the robot

Run it offline first (`offline_eval.sh`), then on the robot only with the area clear, the remote in hand and
someone ready to damp it. The real-robot runner does not exist yet (see README status).
