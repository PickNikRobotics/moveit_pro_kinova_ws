# kinova_gen3_mock: comment details

Details that are too long for an inline comment. Sorted by file, then by line.
Paths are relative to this package.

## description/picknik_kinova_gen3.xacro

### Line 25: `gripper` arg

- `none`: no gripper. `tool_frame` and `grasp_link` are at the wrist flange.
- `robotiq_2f_85`: the Robotiq 2F-85 on the Kinova internal bus, as Kinova sells it.
- The gripper joint name (`gripper_joint_name`) and `use_internal_bus_gripper_comm` follow from this value. They are not separate urdf_params.
- A gripper also needs `robotiq_gripper_controller` in `controllers_active_at_startup`, in `kinova_gen3_mock` and in `kinova_gen3_hw`. See "Robotiq 2F-85 gripper" in the workspace README.

### Line 87: `ignore_joint_validation` for the 2F-85

- At startup, MujocoSystem checks each URDF joint against the MJCF (it must exist, with the same type and mimic). It also poses each URDF joint on its own and compares the link frames. These frame checks do not apply MuJoCo's equality constraints.
- An equality constraint closes each four-bar linkage of the 2F-85. Also, the fingertips hang from a different parent link in the MJCF than in the URDF.
- So without the constraint, the frame check reports mismatches that the simulated gripper does not have.
- The listed joints skip both checks. `kinova_gen3_sim/test/test_mujoco_models.py` compares the constrained gripper with the URDF instead.

### Line 127: `robotiq_gripper` macro

- This file calls `robotiq_description`'s macro directly, not `kortex_description`'s `load_gripper` wrapper. The wrapper passes a `sim_ignition` argument that the pinned `robotiq_description` does not accept.
- Gripper hardware for each `hardware_interface`:
  - `mock`: the gripper's own `<ros2_control>` block, with mock components.
  - `physical`: the gripper joint is in the Kortex hardware block (internal bus).
  - `mujoco`: MuJoCo simulates the gripper from the gripper scene that the MuJoCo block loads.

### Line 142: `grasp_link`

- The controller configuration (JTAC, VFC) and the SRDF `manipulator` chain name `grasp_link` as the tool point.
- With the 2F-85, the offset from `robotiq_85_base_link` is in the joint `origin` below the comment. That offset is the value to change if the tool point moves.
