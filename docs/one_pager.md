# G1 Insulation: one-pager (draft)

**Challenge (OIKOS):** a Unitree G1 humanoid insulates a prefab timber-frame wall at the factory's existing assembly table, learning the motion from teleoperated human demonstrations.

**Problem.** Workers press oversize mineral-wool or wood-fibre batts by hand into bays about 62.5 cm wide in walls lying flat on a table. The work is repetitive and bent-over, the dust irritates skin and lungs, and labour is short. Classic automation struggles with soft, deformable material.

**Our approach.**
1. **Teleoperation:** an XR headset drives the G1's arms and hands while Unitree's balance controller keeps the robot standing during pressing.
2. **Demonstrations:** about 40–60 episodes of one consistent strategy (grasp → place → press flush with both palms → retract).
3. **Learning:** an ACT policy trained with LeRobot, compared against open-loop replay of a recorded demo.
4. **Measurement:** an RGB-D camera scores every run for fill %, edge gaps (mm) and flushness against the stud tops (mm), giving an objective success rate.

**Results.** *TBD: success rate and fill quality for policy vs replay vs human (from `fill_quality/summarise.py`).*

**Handling deformable material.** *TBD: what worked (two-handed pinch, palm pressing order), what failed.*

**Transfer to production.**
- No change to the line: the robot works at the existing table height.
- The same pipeline adapts to new bay sizes or materials by recording new demos; the measurement script doubles as quality control for human work.
- *TBD: cycle time vs human, failure modes, next steps.*

**Open data.** Dataset `slolla1/G1_Dex3_InsulateBay` on Hugging Face *(TBD)* · Code: *repo link TBD*

**Team.** *TBD*
