# Motion diagnostics

The optional motion model in Navigator follows waypoint targets with bounded
rotor response. A waypoint that remains active for over 30 simulated seconds
is cancelled as blocked. Cancellation retains velocity for the hold controller
to brake. Nominal motion retains its original timing.

`motion_diagnostics()` returns per-episode measurements. Tracking p95 and max
are distances in world units from the commanded waypoint segment, over the
latest 4096 moving samples. The sample count is cumulative. Response lag is
the accumulated commanded response wait in seconds. Interrupted steps count
cancelled active targets, including timeouts. Stopping distance accumulates
distance traveled while braking after the latest interruption. Recovery time
measures the braking interval, ending when air velocity falls below 0.05 world
units per second. Wind displacement is a cumulative estimate of disturbance
magnitude from local wind and the hold/movement disturbance scale, including
waits. It is not net position error or an independently measured trajectory.

These are simulator diagnostics. Calibrated response traces, physical units,
wind identification and held-out validation are still required before using
these values as platform limits. Run the fixture with
`godot --headless --path . --script res://training/tests/motion_diagnostics.gd`.
