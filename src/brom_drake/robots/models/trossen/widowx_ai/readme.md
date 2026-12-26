# Trossen WidowX AI

`widowx_ai.urdf` and `meshes/` come from Trossen Robotics'
[trossen_arm_description](https://github.com/TrossenRobotics/trossen_arm_description)
repository (commit `1f36d47`):

- `urdf/generated/wxai/wxai_base.urdf`
- `meshes/wxai/*.stl` (only the meshes that URDF uses)

They are distributed under the BSD-3-Clause license (see `LICENSE`).

## Changes for brom_drake

- Mesh paths are relative (`./meshes/...`) instead of `package://trossen_arm_description/...`.
- The gripper is locked closed: its two carriage joints (`left_carriage_joint`, and
  `right_carriage_joint`, which mimicked it) are `fixed` at their closed position (0)
  instead of `prismatic`. So the model has only the arm's 6 joints.
- The material's texture (`trossen_black.png`) is replaced by a dark grey color.
- The robot is named `trossen_widowx_ai`.

The URDF has no `<transmission>` elements; `DrakeReadyURDFConverter` adds an actuator
for each of the 6 joints when the model is loaded (as `TrossenWidowXAIStation` does).
The effort limits are 27 N·m for `joint_0` to `joint_2` and 7 N·m for `joint_3` to
`joint_5`. The URDF models no rotor inertia or joint friction.

Useful frames:

- `base_link`: the base of the arm (welded to the world by `TrossenWidowXAIStation`).
- `link_6`: the wrist; its x-axis points out of the wrist, toward the fingers.
- `ee_gripper_link`: between the fingertips, 0.156 m along `link_6`'s x-axis.
