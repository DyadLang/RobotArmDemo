# UR5e description

`ur5e.urdf` is the UR5e robot description published by Universal Robots, expanded from its
xacro template to plain URDF. Nothing else was changed, apart from replacing a local path in
the header comment.

- **Source:** https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
  at commit `d2d53bb3dd80ff343852c01464474fd2aee18453`
- **Licence:** BSD-3-Clause, see [`LICENSE`](./LICENSE). The repository's README puts some
  newer models' meshes under separate terms; the UR5e is not one of them.
- **Meshes** are referred to by the URDF but are not included here.
- **Expanded with** xacro 2.2.0:
  `xacro urdf/ur.urdf.xacro name:=ur5e ur_type:=ur5e`

The source marks the base link's mass (4 kg) as possibly incorrect. The base is fixed to the
floor, so it does not affect how the arm moves.

"UR5e" is a product of Universal Robots A/S, who are not involved in this demo.
