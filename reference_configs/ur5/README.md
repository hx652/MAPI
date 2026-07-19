# UR5 MoveIt reference configuration

This directory is the single-arm reference used when MAPI expands the source
dataset's robot into a namespaced multi-arm MoveIt model.  These files are
templates, not planner-ready multi-arm output: the exporter must prefix joint
and link names and duplicate group-scoped settings for every arm instance.

## Identified model

The source dataset uses the classic six-axis Universal Robots **UR5** model
(the CB3-era UR5, not UR5e).  The identification is based on:

- `decentralized-multiarm/environment/UR5.py`, whose arm group contains the six
  standard UR5 joints and whose limits match the source URDF;
- `dataset_builder/assets/ur5/ur5_training.urdf`, whose robot name is `ur5`,
  whose dimensions are the classic UR5 dimensions, and whose active chain is
  `base_link` to `ee_link`;
- SHA-256 of that source URDF:
  `7719d8319f0dc06923f7f74fd38de853fe29707b85d8232a82436e0a1888f902`.

The source files live in `/home/fainic/data/make_dataset`.  The dataset builder
copy and the original `decentralized-multiarm` copy of `ur5_training.urdf` have
the same checksum.

## File roles

- `model.yaml`: provenance and exporter expansion rules.
- `semantic.yaml`: source-chain order and single-arm collision exemptions.
- `joint_limits.yaml`: URDF velocity limits plus conservative acceleration
  limits used by the official Universal Robots ROS 2 MoveIt configuration.
- `kinematics.yaml`: typical MoveIt KDL IK configuration.
- `ompl_planning.yaml`: a minimal OMPL pipeline using RRTConnect for initial
  single-arm paths.
- `planner.json`: an example complete-method run configuration.  Its method
  version and Stop-N-Go-specific parameters must be replaced when the actual
  planner protocol is finalized.

No jerk limit is available in the source URDF or the official UR MoveIt
configuration, so jerk limits are explicitly disabled instead of inventing a
robot capability.

## Export expansion

For arm index `i`, the exporter should:

1. rename each source joint/link with prefix `arm_<i>_`;
2. replace the template group `arm` with the group generated from
   `group_name_template` (normally `arm_<i>`);
3. duplicate joint-limit entries using prefixed joint names;
4. duplicate the `arm` entries in `kinematics.yaml` and
   `ompl_planning.yaml` for every generated planning group;
5. preserve the pipeline-wide OMPL settings and planner configurations once.

The acceleration, kinematics, pipeline, and collision-exemption defaults were
cross-checked against the official Universal Robots ROS 2 driver MoveIt config:

- <https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/main/ur_moveit_config/config>
- <https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_moveit_config/srdf/ur_macro.srdf.xacro>
