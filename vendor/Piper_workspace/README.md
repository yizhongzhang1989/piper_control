# Reused Piper X packages

Source: <https://github.com/madderscientist/Piper_workspace>, commit
`b206698c25e946efc22a47c8d62edd8f2e01d781` (snapshot 2026-11-25).

The shipped packages are the driver, interfaces, robot description, gravity and
friction calibration. Cameras, insertion tasks, teaching controllers and the
upstream dashboard are not included. `SHA256SUMS` records the original snapshot;
`SHA256SUMS.patched` records the current shipped source and resources. Historical
standalone patches have already been applied and retired; use Git history to
inspect changes, not to apply them again to this tree.

Licensing follows each package's package.xml: driver Apache-2.0/MIT, interfaces
Apache-2.0, description MIT, calibration packages Apache-2.0. Mesh notices are in
src/piper_description/LICENSE; the dynamics model MIT notice remains in
src/piper_x_driver/piper_x_driver/gravity.py. Model provenance:

- piper_ros humble `017ffefa64511bc6325bd77ddc4e16065c152051` (RosenYin, MIT).
- agx_arm_urdf `680fa925cd00db7e2628563d2edc5540963045de` (aalicecc, MIT).

## Build and configuration

Build from the Piper repository root with `bash scripts/build_ros.sh` and source
that workspace's install/setup.bash. There is no separate vendor build/install
workflow. Public launch entry points accept one `config:=FILE`; the default is
`../../config/piper.yaml`. Calibration paths are relative to that YAML. Another
physical arm needs its own calibration. FleetConfig still accepts a directory
for native tools and tests; examples live in `../../config/examples`.

The description resources, calibration packages, diagnostic helpers and their
tests remain public native capabilities. They are retained even when the main
controller does not import them directly. Do not remove their source CAD or
license provenance merely because runtime URDFs reference generated meshes.

From this directory, verify the shipped snapshot without starting devices:

```bash
sha256sum --check SHA256SUMS.patched --status
```

Set `PIPER_BUILD_TESTING=ON` for the root build to compile native tests. SocketCAN
integration tests require a private virtual CAN network; see
[controlled startup](../../docs/controlled-startup.md). No build step starts an arm.

## Current integration behavior

The optional position_hold_on_timeout parameter preserves the last MIT position
and gains on command timeout, with zero velocity and extra torque. Gravity and
friction compensation continue. The unified control launch enables persistent
hold; it does not depend on Dashboard lifetime. Fresh feedback is required for
MIT readiness; firmware teaching is not cleared simply to initialize control.

Normal MIT shutdown latches a stationary motor position hold and closes CAN
without changing firmware mode or motor power. Motor-local control retains the
last output; host compensation updates end with the process. Physical teaching
still takes priority, and closing a read-only transport never sends commands.

Bilateral teaching names are relative to each robot namespace. A station may
explicitly remap a pair to a shared teaching group. The module does not select a
ROS domain or give unrelated arms a shared global teaching channel.

Controlled startup seeds its MIT hold in motor encoder coordinates when present;
joint-angle feedback remains the gravity and kinematics input. Both coordinates
remain bounded through transfer. This does not relax ownership, freshness,
stationarity, transmit confirmation or displacement checks. Observe/prepare are
passive; controlled startup requires an explicit transaction and never enables a
disabled motor. Normal MIT startup remains a separate explicit hardware mode.
