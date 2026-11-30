# G1 Insulation: one-pager (draft)

**Challenge (OIKOS):** a Unitree G1 humanoid insulates a prefab timber-frame wall at the factory's existing assembly table, learning the motion from human demonstrations.

**Problem.** Workers press oversize mineral-wool or wood-fibre batts by hand into the bays of walls lying flat on a table. The work is repetitive and bent-over, the fibres irritate skin and lungs, and labour is short. Classic automation struggles with soft, deformable material.

**What we learned first (simulation of the measured setup).** From one standing spot the G1's palms reach only ~18 cm into the 51.8 cm bay. So instead of pick-and-place we split the job the way a person working at a wide table would:
1. **slide_in:** from the far side, push the batt (lying on a flat surface at rim height) part-way over the bay;
2. walk round to the near side (Unitree's own walking controller);
3. **seat_press:** pull the batt in so it drops into the bay, then press it flush with both palms: middle, left, right.

**Our approach.**
1. **Digital twin + game controller:** a MuJoCo twin mirrors the real robot; an ordinary game controller steers the twin's palms, and the real arms follow with speed limits, collision checks and table rules. Unitree's balance controller keeps the robot standing. (Meta Quest 3 VR teleop also works, in the sim and on the robot, but tracking dropouts made it less reliable for us.)
2. **Demonstrations:** about 30 trials of one consistent strategy, each recorded as two phases (head camera + joints at 30 Hz).
3. **Learning:** an ACT policy per phase trained with LeRobot, compared against open-loop replay of a recorded demo.
4. **Measurement:** an RGB-D camera scores every run for fill %, edge gaps (mm) and flushness against the timber rim (mm), giving an objective success rate.

**Results.** *TBD: success rate and fill quality for policy vs. replay vs. human (from `fill_quality/summarise.py`).*

**Handling deformable material.** Palms only (the hands were not working on the event robot): pushing slides the batt as one piece, and pressing in a fixed order (middle, then edges) seats it without folding. *TBD: what worked, what failed.*

**Transfer to production.**
- No change to the line: the robot works at the existing table height.
- The same pipeline adapts to new bay sizes or materials by recording new demos; the measurement script doubles as quality control for human work.
- The reach study says where a humanoid needs to stand, or step, for a given bay size.
- *TBD: cycle time vs. a human, failure modes, next steps.*

**Open data and code.** Dataset on Hugging Face *(TBD)* · Code, sim and docs: this repository.

**Team.** *TBD*
