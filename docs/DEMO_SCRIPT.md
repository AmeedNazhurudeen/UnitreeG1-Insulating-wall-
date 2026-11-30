# Demo script: slide in + seat and press (real G1, game controller, digital twin)

The protocol we follow to record the real-robot demos. How the twin and the controller work: [GAMEPAD_TWIN.md](GAMEPAD_TWIN.md).

## The task (one "trial" = 2 recorded phases)
Layout: a flat surface at rim height along the bay's FAR long side. Video: `docs/concept_slide_press.mp4`.
1. **slide_in** (recorded): the batt lies flat on that surface. The robot stands behind the surface and pushes the
   batt with both palms so it slides part of the way over the bay. Retract.
2. **walk** (NOT recorded, D-pad): walk round to the bay's other long side, stop at the floor mark.
3. **seat_press** (recorded): palms down on the batt, pull it the rest of the way so it drops in, then press it flush
   with both palms: **middle -> left -> right**, then retract.

ACT only learns arm movements, so the walk in between is done the same way every time and is not learned.

## How many
| | per phase | time |
|---|---|---|
| target | **30 good trials** (30 slide_in + 30 seat_press) | ~1 h (most of it is putting the batt back) |
| minimum to train | 20 good trials | ~40 min |
| first | 3 practice trials (not recorded) | 5 min |

Throw away every bad try immediately (BACK). 20 clean demos beat 50 messy ones.

## Before the first trial (once)
1. Tape marks on the floor: **A** = robot feet behind the flat surface (slide_in), **B** = robot feet at the bay's free long side (seat_press).
2. Tape marks for the batt start position on the flat surface. Vary it by **±2-3 cm** between trials (not more).
3. Check the controller: `python sim/gamepad.py` (press every button, names must match).
4. Robot standing (balance mode), hoist slack, someone at the e-stop.
5. Robot on mark A (behind the flat surface, 30 cm back). Start: `scripts/record_demos.sh 0.30 --start far` -> type `live`
   -> START (palms up) -> `walk`.
6. Measure the flat surface: width and height. If not 62 cm / 81 cm: add `--flat-surface <width>,<height>`.

## One trial (operator + helper)
| # | who | what |
|---|---|---|
| 1 | helper | batt on its tape mark, then step out of the camera view |
| 2 | operator | robot on mark A, palms in the ready pose (START) |
| 3 | operator | **A** (record slide_in) -> Y (palms forward) -> palms behind the batt edge -> push slowly -> retract -> **B** |
| 4 | operator | D-pad: walk to mark B (same path every time), then type `spot near` (twin jumps to mark B) |
| 5 | operator | **A** (record seat_press) -> X (palms down) -> palms on the batt, pull it in -> press **middle**, **left**, **right** (RT) -> retract -> START -> **B** |
| 6 | helper | (optional) note the result; take the batt out, back to the start mark |
| 7 | operator | walk back to mark A, then type `spot far` |

## Rules that make the data good
- **Same order and same style every time.** Slow, smooth stick moves. No "trying things" while recording.
- Start and end every recording with the palms in the **ready pose** (START), still for ~1 s.
- Keep people, hands and phones **out of the head camera view** while recording.
- A failed try: **BACK** (thrown away, the phase stays the same). Also `discard` in the terminal.
- The overlay shows the next phase ("next: [slide_in]"). Wrong phase? Type `phase slide_in` or `phase seat_press`.
- Watch the waist temperature in the terminal; pause if it gets above ~85 C.

## Controller
Left stick = palms forward/back + sideways · Right stick = up/down + apart/together · RT = press down ·
LT held = slow · X = palms down · Y = palms forward · START = ready pose · D-pad = walk · LB/RB = turn ·
**A = record · B = save · BACK = STOP all**

## After recording
Data: `~/datasets/g1_insulation_twin/slide_in/` and `.../seat_press/`. Replay one (backup demo):
`play ~/datasets/g1_insulation_twin/seat_press/episode_0003` (in `live`).
