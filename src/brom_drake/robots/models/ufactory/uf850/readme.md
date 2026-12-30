# UFACTORY 850 (UF850)

`uf850.urdf` and `meshes/` come from UFACTORY's
[xarm_ros2](https://github.com/xArm-Developer/xarm_ros2) repository
(package `xarm_description`, commit `6fb707b`):

- `uf850.urdf` was generated with `xacro` from
  `urdf/xarm_device.urdf.xacro dof:=6 robot_type:=uf850`.
- `meshes/visual/*.stl` and `meshes/collision/*.stl` are copies of
  `meshes/uf850/visual/*.stl` and `meshes/uf850/collision/*.stl`.

They are distributed under the BSD-3-Clause license (see `LICENSE`).

## Changes for brom_drake

- Mesh paths are relative (`./meshes/...`) instead of `package://xarm_description/...`.
- The base link is named `base_link` instead of `link_base`, as `ClassicalArmStation`
  expects. The mesh file keeps its name (`link_base.stl`).
- The `world` link and its fixed joint are removed (the station welds the base).
- The `<ros2_control>`, `<gazebo>` and `<transmission>` elements, and the materials no
  link uses, are removed.
- The robot is named `ufactory_uf850`.

`DrakeReadyURDFConverter` adds an actuator for each of the 6 joints when the model is
loaded (as `UF850Station` does).

## What the numbers are, and are not

| | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 |
|---|---|---|---|---|---|---|
| Effort limit (N·m) | 382.5 | 382.5 | 243.525 | 117.3 | 38.25 | 38.25 |
| Damping (N·m·s/rad) | 16.6 | 12.5 | 4.0 | 3.6 | 3.45 | 3.4 |
| Coulomb friction (N·m) | 9.6 | 12.1 | 5.5 | 2.2 | 3.2 | 1.1 |

- The **effort limits** are peak torques: UFACTORY's `config/uf850/joint_limits.yaml`
  computes them as rated motor torque x gear ratio (100) x overload limit (2.55).
- The **friction and damping** are UFACTORY's, but the repository does not say how they
  were found. Do not present a simulation with them as measured UF850 performance.
- The **link masses and inertias** come from the file that `xarm_description` uses for
  the UF850 by default, `config/link_inertial/xarm6_type12_HT_LDBR2.yaml`. Despite the
  `xarm6` prefix, type 12 is UFACTORY's code for the UF850 (see `common.link.xacro`).
  The whole arm, base included, comes to 19.845 kg.
- The **velocity limit** is 3.14 rad/s for every joint. Drake stores it but does not
  enforce it in simulation (it does enforce the effort limits, without a warning).
  UFACTORY's MoveIt configuration plans with less: 2.14 rad/s and 10 rad/s^2.
- The URDF has **no motor (rotor) inertia**. `UF850Station` adds a placeholder of
  0.1 kg·m² per joint, the value brom_drake uses for the Kinova Gen3.

`UF850Station` also turns off contact between `link4` and `link6`: Drake collides the
convex hulls of the meshes, and those two overlap near joint5's limits although the
meshes never touch.

## Useful frames

- `base_link`: the base of the arm (welded to the world by `UF850Station`).
- `link6`: the tool flange; its z-axis points out of the flange.
- `link_eef`: the same frame as `link6`.
