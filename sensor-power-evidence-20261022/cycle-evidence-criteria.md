# Criteria for complete-cycle energy and a fair firmware comparison

The schedule anchor is `captureStartedMs` before waking the accelerometer in
`Core/Src/main.c`; `SensorCaptureSchedule_WakeResult` stores that value. The next
nominal deadline is that anchor plus 900000 ms, not 15 minutes after the server
receipt. Pending delivery and session establishment take precedence over a new
capture. A late receipt can therefore delay the next capture beyond its deadline.

A complete steady cycle must include two consecutive capture-start markers, all
4096 XYZ samples of the first capture, temperature/battery reads, fragment
transmissions and retries, final server confirmation persisted on the sensor,
and idle/control activity up to the next start. Confirm identity, session,
sequence, metadata, sample coverage, CRC and backend publication separately.
An HTTP 200 alone does not prove final durable capture completion.

For this recording, Setup at 20:53:45.536 UTC is the earlier candidate05 image
released by the preflight read under reset. Its capture-start marker at
20:53:48.392 UTC was interrupted by programming and must be excluded. Candidate06
starts at the next Setup, 20:54:03.392 UTC; its first complete candidate cycle is
anchored at 20:54:04.476 UTC. Keep boot IDs separate from persistent protocol
capture sequences: repeated starts around resets are not additional delivered
captures. The candidate06 normal-image ELF SHA-256 is
`16696e608ce69d2661b84ca7d69f835967589a506a0087f1c75c8f2e41ba6a6c`.

Integrate raw current and power using ESP `device_ms` with trapezoids. Clip only
at explicit UTC boundaries using the adjacent samples; preserve signed readings
and RF peaks. Report sample gaps, resets, wraps and boundary coverage. Do not
silently bridge recording gaps or interpolate radio-energy bursts across them.
Report charge in microampere-hours, energy in millijoules/joules, and actual
duration/current averaged over the complete interval.

The helper flags ESP deltas over 15 ms for this 100 Hz source, valid-device-time
host timestamp collisions separately, ambiguities at a UTC boundary, source UTC
regressions, resets, and gross ESP/UTC duration inconsistency. Its explicit gross
duration tolerance is max(100 ms, 0.1% of host duration); this is a coverage guard,
not certification of either clock's absolute accuracy. Plot generation verifies
the audited prefix hashes/lengths (allowing append-only recording), rechecks the
fresh snapshot's coverage, and uses the exact same clipped trapezoids for the
energy total and cumulative curve.

The first available `server-on` record starts during sequence 1 at sample 798,
and recording changes folder before sequence 1 finishes. It is a partial recovery
observation. Its final receipt is at 2026-10-22T20:46:13.604+00:00. Neither this
partial transmission nor its following idle window is a complete cycle.

Old and optimized firmware require the same physical board, radio, supply, INA
zero/shunt configuration, probe condition, bridge/backend availability, RF path,
radio configuration, complete delivered sample count and timing boundaries.
Compare the duty and retry counts alongside energy. Prior measurements with
server receipt unavailable cannot establish savings against a later healthy
network: restoring the network itself ends long RX/retry windows.

Firmware programming normally preserves the external FRAM, and the reviewed
changes do not alter its journal formats or identity. Nevertheless, do not flash
mid-delivery: a reboot re-JOINs and can restart a pending capture replay. A reset
also resets the RAM-only schedule (`first=1`), causing an immediate capture after
association. Exclude boot/provisioning transients from steady-cycle comparisons;
retain programming logs and hashes and verify the production image after use.

Only the complete optimized cycle's absolute consumption can be claimed until a
matched original cycle is recorded. Small idle differences measured previously
are below the nominal 25 microampere shunt-current step and do not establish a
reproducible idle improvement by themselves.
