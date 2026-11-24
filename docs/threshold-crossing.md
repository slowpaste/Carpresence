# Threshold recording: blocked route diagnosis

Recording: `runs/run-20261123-224844.zip`, Git blob
`e8efd89956abc9277e5de081d2284f38c131f50f`; events SHA-256
`bb5b0334ba46c6be1a61472fce5e449fbb564875178a71a84afce34f56fe4c1f`.
See also [the recording notes](recorded-runs.md). The truck crosses the transitions
when driven manually. Navigation refusing or abandoning a route is the central
problem; a torque problem is not established by this run.

## Evidence

The brain spends 44.32 s reporting BLOCKED. Around 92–95 s it changes from
FORWARD through BLOCKED/PRESTEER to REVERSE, with peak estimated pitch 5.44 degrees.
The collision counter remains zero: this is not the normal terrain/stall retreat.
Around 97 s the operator crosses the same transition. The video confirms passage.
No new map revision/loop closure occurs around the 93 s stop.

At 117.1–118.6 s, estimated position moves 2.12 cm while median estimated speed is
still 0.05 m/s, followed by the run's one collision/stall retreat. This does not
establish what was contacted. Manual steering, approach and motor output differ.
A bounded crawl-effort experiment passed synthetic load controls, but was held
back: it would not fix refusal to plan and this recording does not establish that
more throttle is appropriate at the contact. No motor/obstacle policy is changed.

Reproduce numerical summaries without decoding camera images:

```
python tests/threshold_recording_audit.py runs/run-20261123-224844.zip
```

The ground-only replay (`tests/floor_recording_audit.cjs ... --run
run-20261123-224844`) observes 20,399 ground updates, zero below-support updates
and 4,553 rejected below-support returns. This is internal consistency evidence,
not physical truth or an exact reconstruction of the live map. The recording
starts with three existing keyframes; it does not contain their initial map.

A pose-conditioned diagnostic reconstruction around 93 s also does not reproduce
the obstruction on the recorded path. The most recent recorded endpoint batches
have no obstacle-band point within 17 cm of that path in the 92–93.5 s window.
This cannot rule out earlier persistent occupancy or a transient depth batch:
brain-state publication samples rather than records every range insertion.

## Missing evidence and the change

The recording has no costmap snapshots, replan reasons or blocked-cell evidence.
It cannot distinguish a transient front-depth guard, persistent occupancy,
terrain exclusions, people exclusions or a planning search failure at that stop.
Inferring that all blocked cells are low floor and removing them would also
remove real obstacles.

`brain_state.navigationDiagnostics` now records replan reasons/counts, whether a
search is pending, the last blocked path point with its clearance, the last
search failure, stall time and guard counts. On an actual blocked path/search,
it captures up to eight nearby evidence entries: occupied voxel columns with
ground and vertical extent, fresh front-depth hits, terrain exclusions and people.
The arrays are bounded and collected only at those diagnostic events. Navigation,
clearance, throttle, floor classification and recovery behavior are unchanged.

## Validation and next test

The diagnostic test exercises real blocked-path handling and source attribution;
terrain/recovery, navigation outcomes and tracking-loss regression tests pass.
Android assembly is checked with the packaged JS compared against tested bytes.
No physical threshold fix is claimed. Another phone recording with this diagnostic
build is needed to identify the exact obstacle/source that makes the planner stop.
