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

## Offline threshold/noise experiment

`tests/threshold_noise_diagnostic.cjs` generates analytic 8×8 range observations of
a step at 25 cm, using the configured sensor mount and lens directions. The
production mapper receives only zone addresses and noisy ranges, not step labels.
Each case has 60 frames at 5 Hz, a fixed noise seed, and either an accurate prior
ground height or one 10 mm too low. Local/served source hashes accompany the output
in `runs/threshold-noise-diagnostic.json`. This is a mapping/clearance experiment;
it has no tyre/body physics and cannot establish successful vehicle crossing.

The current code shows the following behavior with zero injected range noise:

| Actual step | Prior ground reference | Frames with a blocked forward corridor |
| --- | --- | ---: |
| 20 mm | accurate | 0 / 60 |
| 20 mm | 10 mm below physical ground | 60 / 60 |
| 30 mm | accurate | 60 / 60 |

The 20 mm step with the low reference also blocks 60/60 frames with uniform range
noise of ±10 or ±20 mm. The corresponding correctly referenced cases stay clear.
Level floor and the 10 mm step stay clear in these noise cases. Thus this
experiment supports a ground-reference/capability mismatch, not a claim that
range noise alone causes every observed false obstacle. The prior ground error
is an imposed control, not a measured value at the real run's 93 s obstruction.

Navigation currently treats occupied returns 25–165 mm above estimated local
ground as blocking. The height palette shows measured world height on an
automatically scaled Turbo gradient; blue is not a navigation classification.

The 60 mm noiseless case also exposes a limitation: its obstacle can disappear
as the per-column ground estimate changes. This prevents treating the test as a
validated safety classifier, or solving the problem by simply raising the shared
obstacle-band cutoff. Developing crawler-specific traversability requires
separating measured surfaces from what the vehicle may cross, retaining reliable
tall-obstacle/drop checks, and testing noisy/reference-biased floors and steps
alongside the existing low-rock regressions. Production behavior is unchanged.
