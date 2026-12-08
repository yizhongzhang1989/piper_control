# Reused Piper X packages

Source: <https://github.com/madderscientist/Piper_workspace>, commit
`b206698c25e946efc22a47c8d62edd8f2e01d781` (local snapshot 2026-11-25).

Only the existing driver, its interfaces, robot description, gravity calibration,
and friction calibration packages are included. Cameras, insertion tasks,
teaching controllers, and the original dashboard are not included.
`SHA256SUMS` records the original upstream snapshot; `SHA256SUMS.patched` records
the shipped version. Historical patches and current integration changes are documented below. The original
`~/Documents/Piper_workspace` remains untouched.

`../../config/piper.yaml` and the matching `../../config/calibration/` files are
the actual local can1 arm configuration. Calibration is specific to this arm and
end-effector assembly; configure another physical arm with its own parameters.
The upstream calibration commands remain available after building these packages.

Licensing follows each package's `package.xml`: driver Apache-2.0/MIT, interfaces
Apache-2.0, description MIT, calibration packages Apache-2.0. Upstream mesh license
is retained at `src/piper_description/LICENSE`; the dynamics model MIT notice is
retained in `src/piper_x_driver/piper_x_driver/gravity.py`. Model provenance:

* piper_ros humble `017ffefa64511bc6325bd77ddc4e16065c152051` (RosenYin, MIT).
* agx_arm_urdf `680fa925cd00db7e2628563d2edc5540963045de` (aalicecc, MIT).

Build from the repository root with `bash scripts/build_ros.sh`; source the root
`install/setup.bash`. Public launch entry points accept a single `config:=FILE`.
FleetConfig still accepts a directory for upstream tool compatibility.

## Optional persistent position hold patch

`patches/position_hold_on_timeout.patch` is the complete four-file diff against
the pinned source. It adds a default-false, read-only ROS parameter
`position_hold_on_timeout`. When enabled, startup latches the measured joint
pose; a stale MIT command retains its last position/gains and zeros velocity and
extra torque while gravity/friction compensation continues. Stale Cartesian MIT
commands latch measured joint position instead. No firmware mode switch occurs.
The flag and active timeout state are published in `control_state` JSON.

The original default-false behavior and shutdown-to-drag semantics remain
unchanged. Do not terminate or hot-swap an active driver to apply this patch.
Legacy running drivers use the API's separate ROS-only guardian instead.

## Fresh MIT readiness patch

Apply `patches/fresh_mit_readiness.patch` after the position hold patch. It clears
`mit_ready` when fresh CAN/MIT acknowledgement is lost or a hardware check fails.
The same-mode MIT service checks current feedback before taking its idempotent
branch. This fixes a stale status flag; it does not fix a firmware teaching latch
or make mode recovery safe across motor power loss. The original retry frequency
and teaching-end commands are unchanged.

All eight existing/new C++ tests passed against a MockArm, including fixed-pose
timeout retention, continued compensation, no mode writes, and command resumption.
The readiness regression also covers loss, recovery, errors, and ROS service calls.
The example arm configurations are included solely to keep the original tests
reproducible. Build and verify with:

```bash
PIPER_BUILD_TESTING=ON ../../scripts/build_vendor.sh --parallel-workers 2
sha256sum --check SHA256SUMS.patched --status
ROS_DOMAIN_ID=198 ROS_LOCALHOST_ONLY=1 PIPER_CONFIG_DIR="$PWD/../../config/examples" ../../build/piper_x_driver/test_cpp_driver
```

## Instance isolation and controlled startup

The driver resolves bilateral teaching topics/services relative to its own ROS
namespace. A station may explicitly remap a pair to a shared teaching group;
unrelated arms do not share a global teaching channel by default.

Controlled startup computes its initial MIT hold in the motor encoder coordinate
when available, as physical-button recovery already does. Joint-angle feedback
remains the input to gravity and kinematics. Both feedback coordinates remain
bounded during transfer; using the motor coordinate does not relax stationary,
freshness, ownership, transmit confirmation or displacement checks. Regression
tests cover distinct encoder offsets, stable first output, and missing, invalid
or independently moving motor feedback. Startup remains inactive until an
explicit owned transaction is completed; it never enables a disabled motor.
