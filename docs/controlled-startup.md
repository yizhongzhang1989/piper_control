# Explicit controlled startup

Status: deterministic transaction core, opt-in native SocketCAN transport, ROS lifecycle service
and production-controller handover implemented. Physical stationary recovery and ordinary ROS
attachment have been verified; cold startup, calibrated motion and contact remain unverified.
Existing `observe` and `prepare` retain their contracts; ordinary `mit` startup is not this lifecycle.

## Native implementation

`SocketCanArm::Access::ControlledStartup` constructs a passive backend. Explicit preparation
reserves a transaction identity (operation, supervisor and configuration), queries firmware once,
and observes enabled stationary feedback for 0.5 seconds. The proposal expires after one second.
The caller then freezes the computed first output and explicitly activates it. The first nominal
position must equal measured motor encoder coordinates when available, and target velocity must
be zero. Joint-angle feedback remains the gravity/kinematics input; the two coordinates can have
different offsets. `Controller::prepare_startup_hold`
uses the existing production gravity/friction calculation without transmitting, including bounded
gravity position offsets. Handover preserves the nominal target and first encoded output; it does
not replace the nominal target with the compensated actuator position. Model validity still needs
physical verification for the installed tool; a computed proposal does not establish that validity.
Both joint-angle and available motor-encoder displacement remain bounded through transfer.
Missing or nonfinite motor feedback cannot replace an already observed motor coordinate.

The transaction sends standby, waits for its own kernel echo and a newer standby status, sends
all six fixed MIT seed frames, waits for all six echoes, selects CAN MIT, then waits for its echo
and newer MIT status. It then retains the same six bytes while settling; this is not yet a confirmed
stationary hold. Initial control transitions/settling permit at most 0.02 rad/s, at most 0.002 rad
reported excursion, and at most 0.002 rad travel estimated from motor velocity using the larger
endpoint speed. The settling phase must observe 0.1 seconds continuously at or below 0.005 rad/s
within a finite 0.5-second interval. A further 0.5-second stationary holding interval precedes commit.
Preparation and established holding retain the 0.005 rad/s limit. Motor feedback must remain at most
50 ms old and status at most 25 ms old throughout.
An action must reach the transport within 5 ms; each echo/acknowledgement interval is 30 ms.
These are rejection thresholds, not claims about physical control accuracy.

A dedicated native worker continues the fixed hold through commit and interface construction.
Ordinary commands remain blocked until explicit transfer validates current feedback, all echoes
and the exact first controller output. The caller must install a continuously running controller
before transfer. Transfer itself does not create that controller. Cancellation after confirmed
holding retains the same target; cancellation before that point records unconfirmed control.
Closing an active startup stops its worker and reports uncertain rather than a continuing hold.

Native `Control` and `ControlledStartup` instances reserve the CAN interface using a kernel-owned
abstract socket, scoped to the network namespace. Other native observers remain passive and can
coexist. This reservation only excludes participating writers: command monitoring independently
rejects foreign actuator frames. RX processing uses kernel timestamps, own-socket echo identity,
receive overflow checks and a bounded event queue. Each transmitted batch samples wall time before
monotonic time: raw kernel wall timestamps reject earlier frames, and the ordered pair maps current
echoes conservatively late for deadline checks. The fixed epoch estimate only checks clock steps;
its rounding error cannot turn a current first echo into an earlier frame. Sending and acceptance registration share the
RX mutex so an early echo cannot confirm an unrecorded send. Lock order is startup → TX → RX;
the receive thread never acquires the startup lock. Missing timestamps, queue loss, clock jumps,
partial transmission, stale/moving feedback and competing writers latch failure without retries.

After transfer, foreign actuator commands, invalid receive evidence, stale motor feedback or lost
MIT mode latch a fault. The controlled path cannot automatically reclaim mode or resume after
feedback returns. Close never sends drag, reset or disable, including after transfer; stopping the
process does not establish a continuing hold. Legacy startup behavior is unchanged.

## Explicit ROS lifecycle

Select `startup_mode:=controlled` and an immutable `startup_owner_token` of 32–128 characters.
Construction publishes `startup/control_state` and exposes `startup/transaction` using
`piper_x_interfaces/srv/ControlledStartup`; it sends no CAN frames and creates no ordinary command
interfaces. The owner token is not included in status. It is cooperative ownership within the ROS
deployment, not an authentication boundary against participants with ROS parameter access.

Read `status`, then send `prepare`, `freeze`, `activate`, and `commit` with the reported instance
and configuration IDs, the configured owner token and one operation ID. The configuration ID is an
immutable in-memory revision, not a file digest. Runtime model/parameter changes are rejected until
transfer. Firmware preparation runs asynchronously, so status and cancellation remain responsive.
Repeated requests resolve the existing operation and do not replay firmware queries or mode writes.
An accepted response means the request was accepted; poll the phase for its actual outcome.

Commit requires `ready` and retirement of the previous public `control_state` publisher. Native
holding continues while the production controller and ordinary ROS interfaces are initialized.
The first normal watchdog tick retains the exact frozen bytes; subsequent ticks use the existing
controller calculation. Public control state is withheld until transfer. `running` identifies the
completed handover, not robot movement. The Python hardware backend rejects pending, faulted or
stale lifecycle state before configuration, enable or target publication.

`cancel` before activation sends no actuator commands. After confirmed holding it retains the
same output and never creates ordinary control interfaces. After transfer it rejects startup
cancellation: the current controller's stop transaction owns stopping. Loss of the requesting
client does not terminate the native hold or interrupt an accepted commit. Cancellation during
settling retains the same accepted output within its existing speed/travel/time bounds, reports
`hold_confirmed=false`, and enters `held_cancelled` only after quiet is observed. It never advances
to commit. A three-second commit deadline cancels advancement and retains the same hold only while
its evidence remains valid.

`prepare_recovery` explicitly selects stationary reseeding of an already enabled CAN MIT arm.
It requires one second of fresh stationary observation without another actuator writer, preserves
the firmware mode, and sends only the six frozen MIT frames on activation. It neither guesses nor
claims to inherit a previous firmware target: the production controller computes a new proposal
from current measurements. Preparation, full transmit confirmation, bounded settling, holding and
commit are still required. Intent cannot change within an operation; ordinary `prepare` still
rejects existing CAN control. This path is not automatically selected after a fault or partial send.
Its intent is included as `controlled_startup.reseed_existing_mit` in control-state telemetry.

The transport regression executable refuses the parent network namespace and requires a private
`testcan0`. To run the four native suites after building the driver, source the ROS/driver overlay
and set `PIPER_CONFIG_DIR` to the repository's `config/examples`, then:

```bash
export PIPER_TEST_PARENT_NETNS="$(readlink /proc/self/ns/net)"
PIPER_TEST_VCAN=1 ROS_DOMAIN_ID=198 ROS_LOCALHOST_ONLY=1 \
unshare --user --map-root-user --net bash -c '
  set -e
  ip link set lo up
  ip link add testcan0 type vcan
  ip link set testcan0 up
  for suite in test_controlled_startup test_startup_transport test_cpp_driver test_mit_adoption; do
    "$1/$suite"
  done
' _ /path/to/build/piper_x_driver
```

Run the timing-sensitive suites after compilation has finished. A missed deadline must remain a
failure; tests never widen the activation limits to accommodate machine load. The virtual ECHO
override exists only in the isolated test executable, never as an installed runtime option.

The transport suite includes actual ROS clients and `DriverNode` in the private network namespace:
passive startup, cancellation during a withheld firmware response, cancellation of a confirmed
hold, and commit after the caller exits. Firmware and physical ECHO are explicit test fixtures.
The production controller tests compare prepared output against the existing startup calculation,
verify exact initial retention, and verify a latched mode-loss fault. Timing failures are retained
as failures; acknowledgement limits are not relaxed to make tests pass.

The initial regression passed 17 core, 18 ROS/transport, 34 controller and 15 existing adoption
tests, but repeated and installed tests exposed intermittent five-of-six echo timeouts. Additional
diagnostics identified a received first-axis echo mapped 0.032 microseconds before its issue time
by fixed epoch conversion. The per-batch clock pair corrects that causality error without widening
the 5 ms send, 30 ms acknowledgement or feedback limits. A regression injects 200 microseconds of
fixed-epoch sampling error. Timeout evidence includes phase, elapsed time, echo count and any
ignored earlier echo. Virtual CAN still does not establish physical timing fitness.

After the clock correction, all 85 native tests pass (17 core, 19 ROS/transport, 34 controller,
15 adoption). A source-matched external installation passes all 36 installed core/transport tests.
The Python regression passes 647 tests with 7 conditional skips; those skips are not passes.

A separate physical passive check used the installed backend: construction, five seconds of
observation (986 samples / 982 receive updates), and close transmitted zero frames. An independent
CAN listener over a covering 15-second interval received 3000 status frames, no actuator or firmware
query frames, and no reported receive overflow. Firmware remained at ctrl_mode=2, mode_feedback=6,
teach_status=2. This check never called prepare, activate or commit and does not validate active
holding, stop behavior or a geometric/calibration result.

The installed ROS lifecycle also completed physical preparation, freeze and pre-activation cancel:
one firmware query, 269 independently observed status frames, zero actuator frames and no receive
overflow, followed by clean exit. The frozen production output retained measured nominal joints
and reported its gravity offsets separately. This check used the current arm configuration and
S-V1.9-1 firmware; it did not activate or commit and does not validate the installed tool model.
The first attempt exited before opening CAN because `PIPER_CONFIG_DIR` was missing; that failed
attempt is retained separately. The environment variable is required even with `config_file` set.

A subsequent physical cold-start trial completed the standby/seed/CAN sequence but FAILED the
original immediate-stationarity gate: joint 1 reported -0.016 rad/s for one motor feedback sample.
The driver latched uncertain after eight identical six-axis batches, did not retry or commit, and
left the old public observer running. Its 50 actuator frames were all echoed, with none pending;
no enable, disable, reset or gripper commands were sent. Reported joint angles did not change,
which does not negate the motor velocity evidence. A subsequent five-second passive recording
observed six enabled motors, zero velocities, unchanged reported angles, no actuator writes and
CAN MIT firmware status without errors. This is not a successful cold-start acceptance.

The settling phase and explicit stationary-reseed path address this observed transition and the
resulting already-CAN state. Their current software/hardware validation is tracked separately;
the failed operation itself is not restarted or relabelled successful.

Software validation of settling/reseed: 23 transaction, 21 real-ROS/private-CAN transport,
35 native-controller and 15 adoption tests pass (94 total). A separate clean external installation
passes all 44 installed transaction/transport tests. Python regression against that installed native
module passes 647 with 7 conditional skips. The station's 13 isolated DDS/browser tests also pass.
These include cancellation while settling, an unchanged angle with excessive integrated motor
travel, an unquiet settling timeout, immutable intent, and reseed without mode/enable writes.

## Required behavior

A new inactive instance must receive feedback without enabling motors, configuring Leader/Follower,
ending teaching, selecting a mode, sending a target, or changing the gripper. Destruction before
activation must also transmit no actuator commands. Import and station bringup remain passive.
`observe` remains permanently read-only; activation uses a distinct explicitly selected lifecycle.

The first implementation must cover an already-enabled stationary arm with no current external
MIT writer, including firmware CAN mode not yet selected. It must not depend on disabling the arm,
resetting firmware, guessing the previous hold target, or manufacturing an existing-writer proof.
Disabled activation is a separate explicit operation and cannot silently run as a fallback.

## Transaction and evidence

| Phase | Allowed behavior | Exit evidence |
| --- | --- | --- |
| Inactive | Receive feedback only; no ordinary command subscribers | Immutable lifecycle declaration, zero actuator transmissions |
| Preparing | One explicit firmware identity query; no actuator commands | Supported complete identity response; fresh joint/motor/status feedback; all six enable flags; no errors, active teaching or replay; stationary observation window; no competing actuator writer |
| Prepared | Freeze immutable configuration revision and limited initial target proposal | Current measured joints, velocity/position limits, model and gains; finite expiry; a proposal is not a transmitted or accepted target |
| Selecting control | Explicit activation transaction; ordered standby/CAN transition only | Actual firmware acknowledgements; continuously checked feedback, writer exclusion and displacement bounds; no automatic enable, reset or gripper command |
| Holding candidate | Seed a stationary bounded MIT target from current verified measurements; retain its identity | All six own-socket transmit confirmations, firmware MIT acknowledgement, bounded independent motor velocity and displacement observations |
| Committed | Explicit commit after the hold verification interval | Public interfaces created while the already verified hold continues without an interface-creation gap |
| Aborted / uncertain | Stop advancement and reject new commands; preserve exact event and terminal evidence | Stop/hold confirmation is separate from request acceptance; unconfirmed control or transport outcomes remain uncertain |

An implementation must define and test each transition before enabling the activation service.
Preparation can be asynchronous, but the observation and cancellation paths must remain responsive.
A lost service response must be resolved from the operation identity and reported phase, never by
reissuing activation. A stale proposal, changed configuration or foreign actuator frame invalidates
preparation. Commit cannot imply that compensation, TCP calibration or geometric accuracy passed.

## Stop and recovery requirements

Before any activation command, establish the operation owner and the cancellation path. Before a
new target has been accepted, do not claim a known controlled hold. After an owned hold has been
accepted, cancellation retains the same target and zero target velocity; it does not select drag,
disable, reset, choose a new measured target, or automatically return to an earlier pose.

Loss of feedback, transmit echo, ownership, or mode acknowledgement latches failure. Do not retry
a partially accepted six-axis batch, replace its uncertainty with success, or resume a different
writer. Preserve the observed firmware state and which target frames were actually confirmed.
Recovery requires fresh evidence and a new explicit transaction. Failed startup must not disappear
when the request client exits; lifecycle shutdown and controller supervision require their own tests.

## Verification before a hardware trial

- Unit tests for invalid/stale/moving/partial feedback, unsupported firmware, changed plan/config,
  expired operations, foreign writers, cancellation, lost responses and false acknowledgements.
- Private virtual CAN and actual ROS node tests, with no physical CAN interfaces visible. Verify
  exact outgoing frame classes/order, all-six-axis confirmation, timer responsiveness, no startup
  or pre-activation destruction writes, and no movement/retry after interruption.
- Isolated native build/install; retain the running observer and its binary. Check the installed
  candidate without replacing live control or source artifacts used by running processes.
- A separately recorded finite physical hold trial only after these paths exist and pass. Observe
  the actual workspace, motors, firmware and cameras. Software tests do not establish hardware
  stability, timing, support torque, collision clearance or readiness for calibration motion.

Remaining work includes real firmware evidence for the seed/mode sequence, cancellation between
those steps and behavior after partial transmission. A startup fault is latched; it cannot be resumed
by repeating activation or replaced by an ordinary no-writer startup in already-selected CAN mode.
The distinct `prepare_recovery` operation requires fresh evidence and a new explicitly frozen seed.
The implemented failure state is uncertain; a partial batch never establishes a confirmed stop.
Private virtual CAN simulates firmware and ECHO, and cannot resolve those physical questions.

## Stationary recovery and ordinary ROS attachment, 2026-12-04

A separate explicit `prepare_recovery` operation on the physical CAN interface passed preparation,
fixed-output settling/holding and native controller transfer. The independent 7.3-second trace
contained 1,238 MIT frames per joint, one firmware query, no mode/enable/reset/gripper commands,
no reported receive overflow and no measured velocity during that window. The previous failed
cold-start operation remains failed; this result validates stationary reseeding, not cold startup.
The readonly native publisher was retired only after Ready; the persistent controller remains alive.

A later observation found a fifth-axis velocity excursion with the source friction/adaptive settings.
The existing temporary configuration service disabled both compensation terms without changing
nominal targets or stored configuration. A subsequent five-second independent trace had zero
reported velocity on all joints and exactly 1,000 MIT frames per joint. Fifth-axis measured position
retained a roughly 0.00265-rad error relative to its nominal target. This is not TCP accuracy evidence.
The source profile must not be mistaken for the applied temporary settings.

An ordinary Python ROS service then attached in a separate namespace, retaining the native target
and gains. A 20-second independent CAN check covered lease acquisition, owned stop and release:
no mode/enable commands, no target changes, no reported receive overflow, and maximum observed
speed 0.005 rad/s. These checks do not establish calibration, intentional travel or board contact.

For plain hardware without a tracking profile, `--monitor-motor-velocity` now optionally opens the
existing passive encoder receiver. It exposes the same leased `motion.motor_velocity_guard` setting
and latched stop event as tracking, without coordinate mapping or tracking compensation. Opening
the receiver does not arm it; the default CLI remains unchanged. This option requires local CAN
access and is rejected with simulation or an already monitored tracking profile. A latched event
stops advancing the target; it is a software observation/stop mechanism, not a physical speed limiter.

The plain-monitor constructor/stop regressions and existing related tests pass (85 targeted cases).
The full Python suite passes 652 tests with 7 conditional skips using the installed native overlay;
these simulated/memory/isolated ROS cases are software evidence, not physical motion validation.
