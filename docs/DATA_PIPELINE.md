# Data pipeline

```
recordings (episode_XXXX/)  --labels.csv-->  select  -->  staged copies  -->  convert  -->  LeRobot dataset
        read only                         success+keep+eligible          never the originals     (local, then optionally Hugging Face)
```

## What a recording contains

Per frame at 30 fps: 14 arm joint angles, 12 hand values (6 per hand), for both the observed **state** and the commanded
**action** (26 numbers each), plus one 640x480 **RGB** head-camera image. **No depth was recorded**: the camera server
sends colour only, and it cannot be added to existing episodes.

## Scenarios and the datasets built

| Dataset | Scenarios | Episodes used | Frames |
|---|---|---|---|
| `g1_insulation_push` | S0 + S1: wool lies on top of the cavity, push it in | 4, 5, 7, 8, 9, 10, 11, 12 | 13,708 |
| `g1_insulation_pull` | S2: wool lies ahead of the cavity, pull it back and fit it | 13 | 2,803 |

Excluded, and why: episode 1 (the fall), 2 (killed while recording, its data file is truncated), 3 (the only S0, labeled
failure), 6 (failure). The labeler's default name for S2 is "Batt shifted left 3 cm"; we use S2 for the pull task.
**One pull episode is far too few for ACT**; the push set (8) is small but usable for a first test.

## Where things are

| What | Location |
|---|---|
| Recordings (read only) | `datasets/insulation_real_v1/slide_seat/` |
| Converted datasets | `lerobot_convert/out/local/g1_insulation_{push,pull}` (set `HF_LEROBOT_HOME` to `lerobot_convert/out`) |
| Hugging Face (private) | `tanayranjan/g1_insulation_push`, `tanayranjan/g1_insulation_pull` |
| Converter + environment | `lerobot_convert/` (Unitree's `unitree_lerobot` with our single-camera patch, robot type `Unitree_G1_Inspire_HeadCam`) |

## Notes

- The upstream converter deletes an existing dataset of the same name, so `convert_dataset.sh` refuses unless `--overwrite`.
- LeRobot packs all episodes into one video file per dataset (the push file is about 160 MB), which is over GitHub's 100 MB file limit. Use Hugging Face, or Git LFS.
- Training on the laptop GPU: about 0.12 s/step at batch 4; inference about 9 ms per chunk against a 33 ms budget.
