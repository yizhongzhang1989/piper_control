# Slow Cartesian paths

Cartesian geometry is sampled independently of commanded duration. The planner uses
at least 101 normalized-time samples, with additional samples for path length and
orientation change, then evaluates the same clamped C2 joint spline at the controller
rate. Slowing a path scales timestamps and derivatives; it does not add one IK solve
for every 20 ms of motion.

The earlier time-dependent grid produced 8,833 IK samples for a roughly 23 mm,
177-second precision approach. In a same-path offline comparison using the native
kinematics, planning took approximately 1.092 seconds before and 0.014 seconds after
the change; 501 sampled Cartesian positions differed by about 1 nm at most. A
concurrent passive CAN receiver observed encoder age reaching 102 ms in the older
case and approximately 8 ms in the new case. These are planning and feedback-timing
measurements, not physical robot accuracy results.

Joint interpolation extrema, velocity limits, IK branch continuity, the existing
geometry budget and the 400-second duration bound remain checked. Tests cover
normalized path invariance under time scaling, Cartesian line/circle geometry,
continuous acceleration and invalid-path rejection before execution.

The control rate, gains, firmware mode, lease and stop behavior are unchanged. The
API can reconnect to an externally managed native driver using the existing target-preserving
handoff; restart verification must compare actuator targets, public targets, retained
integral bias and tool frames. A timed-out motion submission has unknown acceptance
until control state is checked; clients must not automatically replay it.
