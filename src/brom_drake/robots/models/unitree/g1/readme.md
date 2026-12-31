# Unitree G1 (29 joints, Dex1-1 grippers)

`g1_29dof_mode_15_with_dex1_1.urdf` and `meshes/` come from Unitree's
[unitree_ros](https://github.com/unitreerobotics/unitree_ros) repository
(`robots/g1_description`, commit `be7cab1`, Dec 24, 2026). They are distributed under
the BSD-3-Clause license (see `LICENSE`).

- The URDF is unchanged. Its meshes are the 37 STL files it names; the two
  `*_rubber_hand.STL` meshes, used only in commented-out parts of the URDF, are left out.
- In Unitree's table of G1 models (`README.md` in `g1_description`), this is
  `mode_machine` 15: 6 joints per leg, 3 waist joints, 7 joints per arm (wrist motors of
  the 5010 type) and a Dex1-1 gripper on each arm (2 prismatic fingers).

## Using it in brom_drake

The URDF's STL collision meshes do not load in Drake as they are ("MakeConvexHull only
applies to .obj, .vtk, and .gltf meshes"). Load it through `DrakeReadyURDFConverter`,
which converts them to OBJ.

Productions use the G1 through a *joint profile*
(`brom_drake.robots.humanoids`): `write_profile_urdfs()` writes a copy of this URDF
in which every joint that the profile does not list is `fixed` at its nominal angle,
and can write a gripper as a model of its own. The bundled profiles are `right_arm`,
`right_arm_waist`, `upper_body` and `whole_body`.

## What the numbers are, and are not

- The **masses, inertias, joint limits and effort limits** are Unitree's. The whole
  robot comes to 34.1 kg in this file, grippers included.
- **Joint damping, friction and motor inertia** are not in the URDF.
- Each **Dex1-1 finger** slides from -0.02 m to 0.0245 m along its axis (0.2 m/s,
  20 N). The URDF does not say which end is open.
- Each foot touches the floor through **four 5 mm spheres**. With every joint at 0, their
  bottoms are 0.7919 m below the pelvis (`G1_STANDING_PELVIS_HEIGHT`).

## Useful frames

- `pelvis`: the root link (a free body unless a station welds it).
- `right_wrist_yaw_link`: the end of the right arm; the right gripper's base
  (`right_dex1_base_link`) is fixed to it, 4.15 cm along its x-axis.
- `d435_link`: the head camera (an Intel RealSense D435 on the real robot).
