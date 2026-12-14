Model assets are derived from `Piper_workspace/src/piper_description` (MIT;
see LICENSE). The driver arm chain, joint limits, meshes, masses, centers of mass
and inertia tensors are reused. The underlying arm parameters originate from
agilexrobotics/agx_arm_urdf commit 680fa925cd00db7e2628563d2edc5540963045de.

Only package mesh URLs were changed to relative paths. For gripper_with_wrench,
an extra fixed `driver_flange_to_visual` joint separates the upstream driver's
original `link6` reference from the force-sensor URDF's rotated flange frame.
This preserves the force-sensor assembly geometry while making FK, tool offsets,
simulation and dashboard use the same flange coordinates. The arm uses the
driver's no-gripper URDF limits, including ±170 degrees for joint6.

`gripper.urdf` is the default factory-gripper model; no duplicate model.urdf is stored.
The force sensor and its adapters remain available only through explicit
`end_effector: gripper_with_wrench` selection.
The server serves the selected RobotModel.urdf_path at `/robot/model.urdf` and meshes beneath
`/robot/meshes`. The default TCP coincides with the driver link6 flange frame. Named TCP poses
are runtime/startup configuration, independent of the mechanical URDF. No
implicit 160 mm offset remains; explicit older link6-relative offsets retain
their meaning.

Simulation integrates these rigid bodies under gravity. Nominal gains match the
arm_2 MIT configuration. Optional arm configuration reuses fitted gravity and
friction as estimated joint loads and compensation; see docs/simulation.md.
It does not reproduce motor quantization, firmware timing or contact materials. Optional
angle_offsets update both kinematics and simulation joint origins; their default
is zero because gravity-fit offsets are not independent geometric calibration.
