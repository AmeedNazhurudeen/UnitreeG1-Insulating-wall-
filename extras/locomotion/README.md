# extras/locomotion  (NOT in use)

Opt-in **Quest walking** for the teleop: hold both side grips and use the thumbsticks. It is kept for reference
only. **We decided to run the original teleop without it** after the robot fell and later moved on its own (see
`docs/SAFETY.md`); the later forward-motion incident happened with this code absent and looks like a robot-mode problem
(802 instead of 501), but its cause was never proven.

Files mirror `xr_teleoperate/` paths (`teleop/...`) and add `run_locomotion.py`, `check_quest_walking.py` and
`tools/run_offline_tests.py`. `QUEST_WALKING.md` is the original design document.

State of this copy: speed caps lowered (0.12 m/s forward, 0.10 sideways/backward, 0.15 rad/s turn), walking
commands repeat zero for 1.5 s after motion stops, and startup checks the robot is in Regular mode.
Not validated on hardware.
