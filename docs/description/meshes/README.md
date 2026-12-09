# `description/meshes/`

[Folder: description/](../README.md) · [Docs index](../../README.md)

The STL meshes of Unitree's G1 (one per link: pelvis, legs, waist, arms, Dex3 hand fingers, head, logo), referenced
by `description/g1_29dof_with_hand_rev_1_0.urdf`. They are used unchanged: `scripts/make_robot.py` only rewrites
their paths to absolute `file://` paths so the package folder can live anywhere. BSD-3 licensed (see
`description/LICENSE_unitree_ros`).
