# Deployment readiness

Status remains proposed. No hardware transport or physical operation is enabled by this project.

## Open decisions

Select the platform, firmware, localization source, communications, operating area and responsible reviewers before defining numerical limits. Document units, coordinate frames, clock synchronization, state freshness, vehicle identity, capability negotiation, health, acknowledgments and logging. Inventory each policy input and its onboard, shared-map or communication dependency. Reject candidates with unavailable inputs.

## Review gates

1. Review recorded simulation traces and the input dependency inventory.
2. Review fault-injected simulation, including stale or missing telemetry, conflicting identities, link loss and operator intervention.
3. Review platform-specific hardware-in-the-loop bench evidence.
4. Require separate authorization and qualified supervision for a single-vehicle trial.
5. Require a new decision before any limited multi-vehicle trial.

For each gate, record software and policy hashes, conditions, incidents, disposition and named stop authority. Reopen affected gates after firmware, sensor, timing or policy changes. Maintain a reviewed hazard register, operating envelope, loss-of-link behavior, independent intervention and rollback procedure. Verify applicable local rules with qualified operators.

## Offline trace review

`training/trace_readiness.py` reviews JSONL simulation samples. Supply a JSON limits file with `vehicle_ids`, `frame` and a reviewed positive `max_age_seconds`. Each sample contains a sequence, review and state times in the same clock, frame, link and intervention flags, and vehicle IDs, positions and acknowledgment flags.

```powershell
& .\.venv\Scripts\python.exe training\trace_readiness.py --limits LIMITS.json --trace TRACE.jsonl
```

Any invalid sample latches rejection for the remainder of the trace. Valid samples still require independent review. This harness has no transport or actuation capability. Its checks do not qualify a platform for flight.
