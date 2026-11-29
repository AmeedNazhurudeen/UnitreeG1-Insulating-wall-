# teleop_overlay

Our changes to Unitree's `xr_teleoperate` (pinned at upstream commit `7e5026e`). Files sit at the same relative
paths as in `xr_teleoperate/`, so `tools/overlay.py apply` copies them straight in.

| File | Change |
|---|---|
| `teleop/robot_control/inspire_controller_input.py` | **new.** Maps Quest controller triggers to Inspire hand targets (thumb rotation held) |
| `teleop/robot_control/robot_hand_inspire.py` | uses the new input module for controller mode |
| `teleop/teleop_hand_and_arm.py` | Inspire controller mode (walking disabled), hold-to-quit combo (right A + B), a `[DIAG]` warning when no valid Quest data has arrived |
| `teleop/televuer/src/televuer/televuer.py` | rejects malformed controller frames; `[DIAG]` prints when frames are rejected or become valid |
| `teleop/tests/test_inspire_controller_input.py` | tests for the new input module |
| `QUEST_INSPIRE_CONTROLLERS.md` | how the controller mapping works |

`televuer` is a git submodule upstream, so its change cannot live in the parent repo's history; it is kept here as a whole file.
