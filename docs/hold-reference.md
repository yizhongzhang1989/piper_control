# Experimental local hold reference

`experimental_hold_reference` is an explicit leased operation for small motions from a
stationary, supported MIT hold. It records the measured output joints as a local command
origin while retaining the exact actuator target. It does not change encoder feedback,
TCP frames, mapping offsets, integral bias, gains or firmware mode. Capture and clear
send no actuator commands, and never complete or rewrite a motion result.

The retained support compensation is a local hypothesis, not a gravity calibration or
motion-accuracy certificate. Test subsequent small movements using independent measured
feedback before using the reference for a precision task. Application plans must freeze
`extra.hold_reference.revision`, including a revision whose reference has been cleared.

## Explicit request

The shared Python/ROS client provides
`hold_reference(action, native_identity, expected_actuator_target, excursion_limit_rad=.15)`.
HTTP exposes the same operation at `POST /api/experimental/hold-reference`. `action` is
`capture` or `clear`. Native identity uses the existing PID, process birth ticks, UID and
executable SHA-256 witness; an attached external driver need not be a child of the API.
The caller must separately qualify that native writer and observe a stationary baseline.
No startup, import or ordinary motion captures a reference automatically.

Admission requires an exclusive lease with at least 1.5 seconds remaining, ordinary idle
MIT, fresh output and motor feedback, zero velocity/torque requests, positive confirmed
holding gains, exclusive command/state publishers, healthy native CAN transmission,
returned holding damping, and output/motor speeds at most 0.005 rad/s. Driver target must
exactly match both the backend target and the supplied expected target. Mapping learning,
zero-band reconstruction, dynamics feedforward, other experiments and an armed velocity
guard must be inactive. Capture is serialized with controller publication.

For measured origin `q0`, retained actuator `a0`, mapping `m0` and integral `b0`, subsequent
commands use `a = a0 + ((q-q0) + (m-m0) + (b-b0))`. The captured compensation
`a0-q0-m0-b0` is bounded to 0.2 rad per joint. The explicit local excursion is
0.001–0.15 rad per joint. Planned paths check exact spline position extrema before
admission; joint/pose streaming checks its goal, and the backend rechecks each command
before correction or gain updates. Unbounded twist streaming is unavailable while active.

## Stop, clearing and reconnect

Stop, release, lease expiry and API shutdown retain the same nominal reference and
actuator hold. `clear` preserves the actuator target while expressing its nominal target
through the ordinary mapping and integral again. Confirmed disable clears the reference;
a following enable uses the existing measured-position enable procedure. Disable remains
available. Freedrive, firmware experiments, compensation/gain changes and calibration
require explicit clearing first. Motion limits and velocity monitoring remain configurable.

A successful capture writes a flushed checkpoint file and atomically replaces the old
checkpoint before updating in-memory reference and controller target. A failed write or
rename leaves the live reference unchanged. Restart checks boot/device identity, native
hold agreement, anchor algebra, revision and native process witness. Active references
also require raw feedback and frozen mapping on restart. Invalid reference records and
unreadable/truncated tracking checkpoints refuse startup instead of guessing that no
reference was active. This does not signal or disable the independent native keeper.
File replacement protects process-restart consistency; it is not a storage/power-loss
recovery guarantee. A lost service response must be resolved by inspecting state; do not
retry capture or replay a saved target automatically.

The injected-hardware tests cover unchanged publication, measured feedback, old failed
motion history, real arrival rejection, bounded paths including spline overshoot, stop and
lease boundaries, clear/disable, reconnect, malformed records, unavailable evidence and
failed persistence. Those tests and isolated DDS routing do not establish physical precision.
