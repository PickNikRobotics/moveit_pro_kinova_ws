# kinova_gen3_sim: comment details

Details that are too long for an inline comment. Sorted by file, then by line.
Paths are relative to this package.

## description/mujoco/gen3_7dof_robotiq_2f_85.xml

### Line 743: arm actuators

- The arm actuators are copied from `description/mujoco/gen3_7dof.xml`, and that file's comment gives the reason for the gains.
- `test/test_mujoco_models.py` compares the two files without the gripper, so the gains cannot drift. It ignores comments, so keep only one copy of the reason, in `gen3_7dof.xml`.

### Line 813: knuckle tendon

- The tendon shares the actuator force between the two knuckle joints, so the equality constraint that couples them has less work to do.
- In MuJoCo Menagerie, both knuckle joints turn the same way, and both coefficients have the same sign.
- In this file, the joints are re-expressed to match `robotiq_description`'s URDF, and the right knuckle turns the other way. Its coefficient, and the coefficient of the knuckle equality constraint, therefore have the opposite sign.
- Do not make the signs the same again: with opposite joint directions, equal signs give a tendon length of zero, and the actuator cannot drive the gripper.
