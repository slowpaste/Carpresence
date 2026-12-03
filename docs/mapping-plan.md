# Mapping and environment painting improvement plan

Objective: capable click-to-drive navigation and point painting that users prefer to keep enabled.
The phone remains the only live SLAM/navigation process. Simulator truth is for scoring only.

The [ground/obstacle classification fix](ground-obstacle-classification.md) addresses
below-support front-depth returns lowering ground estimates and voxel-center
rounding turning floor into obstacles. Inclined local ground requires broad measured
support; aligned slope tests pass. Ramp entry/crests, physical validation and the
tighter clearance seen in navigation replay remain open.

The [relay painting worker foundation](relay-painting.md) now processes the real
recording in an isolated renderer with the same outputs as the cockpit painter.
Live relay/client integration and failure isolation remain to be implemented.
The recording also shows two actual coordinate revisions clearing almost all
accumulated paint; correction-aware color continuity is now a concrete priority.

The [shared Fused / Split cockpit](cockpit-views.md) now defaults to a more opaque camera
sphere without a thumbnail and supports close truck inspection. Its ToF circles encode
distance by size. [Gentle side steering assistance](side-steering-assist.md) helps manual
wall approaches while preserving counter-steer and full-lock authority.
The [VR cockpit parity update](vr-parity.md) brings measured painting, calibrated exposure
matching, Fused/Split, sphere/ToF layers, Follow and driving assistance into the headset view.

The [camera timing stress replay](painting-timing.md) extends measured-layout painting
to slower/delayed observations. At 5 Hz / 150 ms, color remains useful but geometry
and coverage worsen; the 250 ms case loses visual tracking to the preserved freshness
guard and fails the evidence gate. Displaced wall returns remain an open quality issue.
The [gated idle scan probes](idle-scan-probes.md) now reduce late low-speed wall
scatter while preserving parked poses. Camera-on/off rest controls and both fitted-sensor
navigation suites pass; the matched one-lap comparison retains the same tight rock
clearance episode. Physical runtime, broader geometry and user preference remain open.

The [measured truck simulation](measured-truck-simulation.md) now uses the November 23
camera calibration, 53 mm / 6.9° front-depth mount and three perimeter ToFs. Current-layout
navigation initially reached two of three targeted goals; between-rocks stopped unreachable.
The [bounded-search follow-up](navigation-search-effort.md) finds a valid path in its captured
map and the combined current replay reaches all three. A subsequent full measured-layout,
phone-input seed-4 replay reaches 11/11 with zero counted contacts (2.9 cm mean final
error); broader reliability remains open. See [sensor compatibility](sensor-install-compatibility.md). Historical
ideal-camera/old-mount scores below are not current-layout acceptance evidence.
Live depth also enforces [frame identity and acquisition age](tof-frame-freshness.md),
including nonconsecutive replay and queued-expiry controls.

Live range validation also rejects [replayed, out-of-order and expired lidar frames](lidar-frame-freshness.md)
before they can add map/paint evidence or refresh autonomous sensor health.
The [camera replay/order checks](camera-replay.md) now keep nonconsecutive JPEG replays
and earlier exposures from adding duplicate colors or reseeding visual motion.

Automatic floor calibration now checks [stationary collection and distinct frames](live-tof-calibration.md#stationary-floor-calibration-collection)
through the real cockpit/phone path. Synthetic flat-floor constancy alone cannot certify that
the vehicle stopped; motion, attitude, stale-state and map/mode transitions abort the fit.

Latest implementation and matched synthetic results: [live range-loss stop](autonomy-range-loss.md), [Android build verification](android-build-verification.md), [paint world extent](paint-world-extent.md), [consistent-loop paint continuity](paint-loop-continuity.md), [live depth calibration](live-tof-calibration.md), [delayed/sparse camera navigation](navigation-delay.md), [color-cache cost](paint-cache.md), [paint visibility](paint-visibility.md),
[IMU terrain retreat](terrain-recovery.md) and [observed clearance and trusted traversal](clearance-confidence.md). The new terrain
response addresses a camera/lidar rollover in the tested room. Broader low-object observation,
localization, physical validation and user preference remain open.

## Acceptance evidence

- Navigation: run the full existing goal suite through SLAM, planner, firmware emulator and
  physics, with noisy sensors and the installed camera, D500, front VL53L7CX and three
  perimeter sensors. Keep camera/lidar-only loss/ablation checks separately labelled.
  Reach feasible goals within 15 cm, stop without sustained contact, and reject unsafe goals.
  Also exercise actual cockpit click selection, cancellation, E-STOP and changes while moving.
- Mapping: score surface precision, missing coverage, ghosts, loop correction and pose error
  against independent simulator geometry. Preserve the collision geometry when colours toggle.
- Painting: compare painted positions, visibility and colours with a separate semantic/depth
  render. Include object edges, low rocks, floor-like objects, turns, textureless ground,
  shadows, delay/jitter, missing depth and disturbed poses. Inferred floor must demonstrate
  high precision (target >=99%) and useful coverage before it is enabled.
- Runtime: bound image/point history and per-frame work; measure painting and rendering costs
  against height-only view. Colour updates must not stall driving or make control depend on
  camera availability. Actual phone performance still requires device evidence.
- User experience: compare rendered before/after views and keep the regular cockpit simple.
  Preference across users cannot be established by a unit test; retain user review as evidence.

## Work sequence

1. Establish reproducible navigation, geometry, paint and performance baselines; record failures.
2. Fix geometry/colour rendering disagreement and exposure/pose/scan alignment. Preserve measured
   range and uncertainty, colour visibility and loop-corrected anchors; reject stale observations.
3. Evaluate conservative multi-frame ground-plane evidence, independent of simulator truth.
   Fuse measured depth checks and local plane support; avoid painting unsupported object edges.
4. Improve navigation where baselines show concrete failures, then rerun held-out goal routes
   and real cockpit click interactions with painting on and off.
5. Audit all evidence against the objective. Keep hardware and preference gaps explicit; do not
   declare the full objective complete based only on narrow simulator checks.

## Starting evidence

The measured-only painter passes its browser regressions and avoids invented floor samples.
The initial single-pair ground-flow experiment has only 76.7–92.8% floor precision on forward
paths despite exact camera poses, so it is not suitable for automatic floor painting yet.
The initial 3D renderer suppressed occupied voxels using an XY-only painted-column key. This
has been fixed and has a silhouette-preservation regression test.

## Verified progress

- Eighteen simulator furniture/trim cuboids now share rendering, mesh ranges, MuJoCo and kinematic collisions.
  Books, cardboard box, sofa, trim and door previously appeared in camera/range data but not
  physics contacts. Direct range/contact tests cover books, box and sofa; all 18 shapes agree.
  Rock meshes and detailed doorframes still differ from the simplified rock/wall physics proxies.
- The survey route now avoids furniture and completes all 20 waypoints with zero contacts.
  Bench results report survey completion, actual physics availability and fixture version.
  The first corrected-world run stalled against the sofa and is invalid as a premapped baseline;
  its apparently good route scores were not used. Original route fixtures remain available;
  `suite=furniture` moves one book-overlapping goal and one book-overlapping start to free space.
- Current `room-solids-v2` cooperative-planner lidar-only reaches 11/11 furniture-aware
  destinations, mean error 5.4 cm, but reports one low-obstacle contact lasting 0.40 s.
  Goal arrival is not safety; 10/11 arrivals are contact-free.
- Lidar plus front VL53L7CX without perimeter reaches 11/11 furniture-aware goals, mean error
  2.5 cm, and 6/6 held-out goals, mean error 2.6 cm, with no physics contacts. A prior frozen
  home map still has no found path at the unchanged 2 cm margin: resumable search stops on
  that fixture. The live run takes a different path through the changing map; it is not proof
  that tight-clearance mapping errors have been resolved.
- Lidar/front-depth/perimeter reaches 11/11 furniture-aware goals (2.4 cm mean error), no
  physics contacts. Negative conservative circle-clearance scores can still disagree with
  rigid-body geometry. These route suites disable camera VO.
- Interactive searches resume in approximately 3 ms slices after braking. Heuristic work,
  duplicate queue entries and active-time budgets are included. Cancel/reset drops a pending
  job; completion validates every sample against the current map and restarts after pose/map
  correction. Collision recovery requests one search rather than restarting it every tick.
  Current route runs report 10.1–11.8 ms maximum control calls on the desktop host, including
  synchronous field preparation/validation. This is not an actual-phone latency guarantee.
- The original blocked-map fixture is committed for reproduction. Its search spans multiple
  control calls, emits zero throttle and stops after bounded retries, with 4.2 ms maximum
  call time in an isolated run. Unit checks prove that paused time does not consume compute
  budget and slicing preserves identical paths; browser checks cover cancellation, braking,
  map changes, map revisions and collision recovery. Larger budgets never mean a 300 ms tick.
- Camera freshness is explicit: stamped exposure identity, legacy/WebRTC frame identities,
  separate image intervals and integrated yaw. KLT does not process repeated images or replace
  its buffers on control-only ticks. Prediction/range/control continue; stale/gapped streams
  reseed. Phone resets discard old images and in-flight decodes from the old map epoch.
  Pure timing and isolated fake-phone/real-JPEG/WebView tests pass.
- VO, painting and ToF image overlays now share calibrated intrinsics, distortion, mount
  rotation and body tilt. Exposure-time pitch/roll interpolation and calibration reseeding
  have independent ideal-geometry tests (1e-5 m / 1e-6 pixel tolerances), including ideal
  translation versus tilt-only motion. This does not validate real tracking or calibration.
- A real Apply-to-phone control now stops driving, clears the map, persists calibration and
  publishes authoritative phone calibration to live cockpits. Isolated tests with separate
  phone/operator storage verify acknowledgement, invalid rejection, restart and synchronization.
- KLT now samples old templates and gradients at the same fractional centre as the target.
  Independent known-image translations reduce accumulated mean error from 3.26/3.33 pixels
  to 0.058/0.046 pixels over 11 steps, with stationary zero-error and >=39 moving survivors.
  A paired 20-second camera/range replay processes 268 images once versus 598 repeated updates.
  Fresh fixed projection scores 1.03 cm pose / 2.51 cm/s velocity RMSE; shared projection with
  estimated tilt scores 1.04 cm / 2.39 cm/s (previously 1.10 / 2.87 before the tracker fix).
  Known-tilt diagnosis scores 1.12 cm / 1.95 cm/s and is never a production input. This did
  not prove floor inference: the earlier uncorrected benchmark accepted none, with rejection
  counters locating most mature candidates at the residual gate; corrected results are below. Single-pair precision
  changes to 91.2/90.4/96.2% for forward/low-rock/sideways, still below the floor-paint target.
- Visual velocity now requires robust consensus and support across image/depth buckets, with
  spread-based variance and an innovation gate. It never marks a track as floor. Independent
  numerical and browser controls verify valid forward/reverse corrections and rejected local,
  mixed and spike observations preserving prediction. Counts/last-observation age are published;
  real JPEG duplicate/reset tests verify one decision per image and cleared confidence on reset.
  Before the production centre fix, a matched camera replay scores 1.05 cm pose / 0.90 cm/s velocity RMSE
  versus the exact former median rule's 1.04 / 2.39. Of 268 images, 220 provide corrections,
  45 are rejected for spread and three lack tracks. More corners do not erase shared uncertainty.
- Camera-enabled lidar/IMU furniture navigation recovers to 10/11 contact-free arrivals, 11/11
  arrivals, mean final error 5.5 cm, two contacts totalling 0.35 s. The immediately preceding
  fractional-tracker run was 9/11 / 5.7 cm / 0.68 s. This still has worse final error than the
  earlier pre-tracker 2.8 cm and does not solve low-obstacle sensing. Survey completes 20/20
  contact-free with 4.3 cm pose error; max desktop control call 11.9 ms. A separate camera-enabled
  lidar/front-VL53L7CX held-out suite passes 6/6 without contact, mean final error 4.3 cm. Front
  depth is prospective; see runs/navigation-visual-confidence-{lidar,tof-heldout}.json.
- Live-paint scoring now optionally runs camera VO using 10 Hz images delayed 50–66 ms. With
  all three range sensors, source pose RMSE is 1.02 cm; across publication phases the stream
  retains 4,890–4,896 cells, scores 95.32-95.33% depth consistency, median depth discrepancy 1.17 cm
  and RGB MAE 4.01-4.10/255 on depth-consistent points. It processes 300 unique camera frames;
  truth stays scorer-only. A separate camera-VO/current-lidar-only replay maps zero front and
  perimeter frames, retains 1,295–1,298 coloured cells, scores 99.37-99.38% depth consistency,
  1.07 cm median depth discrepancy and RGB MAE 2.42-2.44/255; source pose RMSE is 0.99 cm.
  This is sparse scan-plane coverage, not dense floor or full 3D. It extends controlled
  validation to current hardware configuration, not physical calibration or real phone
  performance. Inferred floor remains disabled.
- The original book-overlapping click is scored separately: requested footprint clearance is
  -7 cm; navigation reports adjusted arrival 13.9 cm away, with no contacts. This is not
  evidence that the footprint can occupy the requested point. The 15 cm gate is unchanged.
- The point-robot fallback and its unused grid planner were removed. Failed searches clear
  old plans, retry while stopped and terminate as unreachable. Planner tests cover a
  quantized tight start, bounded escape, a solid dividing wall and steering-arc continuity.
- Short parking arcs track planned curvature and heading. Gear changes finish their arcs;
  up to four corrections are permitted, with earlier termination after repeated lack of
  translation/rotation. Exact-pose firmware/MuJoCo diagnostics pass all four forward/reverse
  turn combinations, ending 1.7–2.1 cm away. This isolates control, not live localization.
- Actual cockpit pointer tests cover selecting/replacing goals while moving, cancellation,
  panning, E-STOP, obstacle/horizon rejection and phone-state replication. Adjusted targets
  have separate markers and a displacement message; failures never count as arrival.
- Interactive simulated range delivery uses mesh geometry, 10 Hz rolling/delayed lidar,
  5 Hz front depth, 20 Hz perimeter readings, noise/filtering and bounded motion histories.
  Unit/browser checks verify cadence, skipped intervals, fresh paint and walking-leg returns.
  Walking people remain range-only models, not complete camera/physics actors.
- Exposure-stamped JPEGs, shared sensor-clock interpolation, map-frame/clock restart handling
  and legacy compatibility have browser regressions. The Kotlin JPEG encoder passes JVM
  tests. The [full Android debug build and 41 JVM tests](android-build-verification.md) now pass;
  hardware timing/calibration still need device evidence.
- Measured paint depth consistency is 93.2%, with 1.47 cm pose RMSE and RGB MAE 4.25/255;
  the matched exact-pose diagnostic scores 99.0%. Geometry/cache regressions pass.
- Historical v1 paired live-publication replay on the corrected survey route retains 4,908–4,912 coloured
  cells at all three state phases versus legacy 4,880/4,872/0, with 94.66–94.67% depth
  consistency and RGB MAE 3.94–3.96/255. Source pose RMSE is 1.10 cm. This uses all three
  sensor types, so it cannot establish current lidar-only quality. The same-source A/B
  establishes timing robustness, not a general accuracy gain from changing the route.
  Fresh range ingestion, bounded sequenced publication, exposure matching and map-revision
  invalidation have controlled browser and isolated relay/WebView regressions. Input
  overwrite/rejection counters expose deliberate latest-packet loss under overload.
- The initial v1 floor evaluator reported zero stricter multi-frame coverage. Corrected
  centre-aware evaluation below recovers sparse tracks in both classifiers; the earlier
  zero was partly a coordinate mismatch. Inferred floor painting remains disabled.

- Truth rendering now uses a reusable native-resolution, single-sample RGBA8/depth target.
  It bypasses antialiasing and Canvas resampling of encoded bytes. Independent CPU mesh-ray
  controls at two poses/four resolutions verify categorical labels, depth within a 1.5 mm
  raster-subpixel envelope, and unchanged ordinary RGB. Latest camera-VO painting scores above use
  native-single-sample-v2 / pixel-centres-v3. Historical scores below that version are not
  comparable as algorithm gains. Current oracle geometry control is 99.72% consistent / RGB
  MAE 2.50/255. Floor colour scoring now checks the real surface at proposed world XY, reports
  missing references and separates interior floor from antialiased silhouette controls.
- A bounded perspective-warped patch experiment recovers 50 true-floor observations out of
  51 initial acceptances, and 35/36 held-out, but only 13/15 unique floor tracks respectively.
  Forward and held-out slow travel each admit an object patch. Colour placement still fails
  on some routes (24.5-26.7/255 RGB error), and 2 mm / 0.2 degree pose perturbations retain only
  three observations from two tracks. No useful dense coverage or 99% precision is proven.
  Pixel-centre correction in this benchmark also recovers the older KLT multi-frame evidence;
  prior zero coverage was partly a coordinate mismatch. Both experiments preserve fitted
  small heights instead of flattening them. They remain disconnected from the live painter
  and navigation. Analytic plane/occlusion/brightness controls and held-out scorer checks pass.

- Production intrinsics now use OpenCV integer pixel centres, centre-preserving resize,
  consistent calibration-mount fitting/undistortion and Canvas overlay conversion. Measured
  values are not shifted on load. COLMAP/NeRF exports add their required 0.5 at serialization;
  capture metadata identifies native/export conventions. Actual Canvas fiducials agree within
  0.044 pixels, while the legacy control misses by up to 0.56. Independent distortion-ramp,
  resize-round-trip, exact image-edge and binary/JSON export tests pass, as do VO/ToF geometry,
  phone calibration-control and measured-paint browser regressions.
- With the unchanged corrected scorer, current camera/lidar painting retains 1,316 cells,
  scores 99.36-99.37% depth consistency and RGB MAE 1.81-1.85/255 (previous 2.42-2.44). All-range
  paint scores 95.17% / 3.43-3.47 RGB MAE, with slightly worse depth consistency and source pose
  RMSE (1.06 versus 1.02 cm). The matched camera replay improves to 0.99 cm / 0.86 cm/s from
  1.05 / 0.90. Report mixed effects, not universal accuracy improvement.
- Quiet post-centre-fix lidar/camera navigation repeats 11/11 arrivals, 10/11 contact-free,
  mean true final error 4.8 cm, two contacts totalling 0.37 s. The concurrent-browser run
  reaches only 10/11: corner-pocket reports stopped-short after four corrections, true error
  12.7 cm. Both runs are retained; success/clearance thresholds are unchanged. Load sensitivity
  remains a real gap. No physical calibration, driving or phone runtime has been verified.

- Post-fix camera/lidar/front-VL53L7CX held-out navigation repeats 6/6 without contact,
  mean error 4.4 cm. The oracle-pose paint diagnostic scores 99.72% consistent / RGB MAE
  1.23/255 versus the prior 2.50 with the same corrected scorer. It is a diagnostic, not
  physical-device evidence. Desktop painted rendering p95 is 3.2 ms versus 3.0 ms height-only;
  actual phone costs and user preference remain unverified.

- Map publication uses cached observed-grid bounds rather than GUI-dependent bounds. The
  unrendered-phone regression previously lost two distant obstacles, 56 occupancy cells and
  a ground sample; all now survive, including rolling-origin shift and reset. Received obstacles
  reject clicks through them. Decoder storage initializes as a replica and rejects malformed
  packets before mutation. Unknown grid padding is removed without changing the MAP1 layout.
- The corrected actual-replica paint replay receives 1,201 lidar-map voxels rather than the
  clipped 351. It retains 1,287-1,290 coloured cells, 99.46% depth consistency and RGB MAE
  1.74-1.79/255. All-range receives 2,819 voxels, 95.88-95.89% consistency / 3.39-3.43 RGB MAE.
  Source poses are unchanged. Current max map messages are 68.9/81.8 kB; mean desktop encoding
  about 0.7 ms. Earlier replay did not initialize replica storage, so its empty height view
  could not validate real displayed geometry. The benchmark now checks actual received geometry.
- Matched settled-camera PNGs and zero-lost-depth-pixel checks cover painted/height views. In
  camera mode unpainted geometry is blue-grey with a legend; height colours remain a separate
  view. Actual user preference and phone rendering/network costs are unverified. Short desktop
  render samples include a height-first timing outlier and do not establish a general speed gain.
- Post-change camera/lidar click navigation retains 11/11 arrivals, 10/11 contact-free, 4.8 cm
  mean final error and 0.37 s contact. A 120 s exploration test still stops after an unreachable
  frontier, with low-obstacle contacts and long inactivity. Retain that failure; frontier
  failure recovery and dynamic/cleared-obstacle colour history need independent validation.

## Remaining work

Investigate tight-clearance map bottlenecks without reducing the clearance margin. Broaden
dynamic and lost-localization cases, including colour history after obstacles move or clear; improve the remaining rock/collision proxy mismatch.
Validate the cooperative planner and synchronous clearance-field work on the actual phone.
Resolve lidar-only low-obstacle contacts using validated camera/ground evidence or measured
depth; do not treat goal arrival as sufficient safety evidence.
The user described current hardware as camera plus flat lidar: report camera/lidar evidence
separately from configurations with perimeter/front ToF. Default route benches disable VO
to isolate range localization; the camera-enabled run is separate and still has contacts.
Extend visual confidence to coherent floor-like objects and improve estimated attitude/ground-plane
accuracy. The paired velocity regression is resolved, but navigation final error remains worse
than the earlier baseline. Floor evidence is now nonzero but too sparse, pose-sensitive and
insufficiently precise. Validate the corrected production pixel-centre model on real devices.
Interactive simulated camera rendering still
follows display cadence; independent cadence/nav benches exercise 15 Hz observations.
Measure actual-phone ingestion/overwrite rates; controlled source accounting does not establish
lossless physical delivery. Improve edge/occlusion rejection and
multi-frame surface evidence without sacrificing useful colour coverage; evaluate weak texture,
lighting, timing/pose disturbances and moving objects. Actual phone runtime/build/calibration
and user review of the resulting map remain necessary.
These gaps prevent declaring the full objective achieved.
## Retained-paint diagnosis checkpoint

The replay now retains its camera-ray depth check and adds independent finite-triangle
surface distance plus RGB at the actual surface location. This separates grazing-view floor
height sensitivity from points far from geometry. In the prospective all-range phase-0 cloud,
439 of 468 camera-depth failures lie within 1 cm of a surface; 467 were already present in the
latest raw return. Its median surface error is 0.60 cm versus 1.30 cm for current camera/lidar,
but floor RGB MAE is 11.57/255 versus 3.09 for walls. The next production target is uncertainty
in measured-floor color projection/boundaries, not blanket ToF deletion or accumulator changes.
These are new diagnostic measurements, not a production accuracy gain. Both sensor replays
and analytic scorer controls pass; full details, exclusions and limitations are in the final
surface-diagnosis section of point-painting.md. Existing navigation/hardware/preference gaps
remain open.

The measured-floor colour-projection experiment improves the original route slightly but
regresses on a separate trajectory with 16 cm source pose error; it remains test-only. A
production fix now prevents local/remote painting during declared map tracking loss and
quarantines queued exposures/ranges until fresh history is available. That flag does not catch
the new route's drift. Per-second traces show zero estimated speed with continuing true/visual
motion, so motion classification and scan-match scheduling are the next investigation. See
point-painting.md for the failed experiment, exact metrics and loss-guard regression controls.

The reproduced low-speed stress drift now has a production fix: fresh, confident visual
movement keeps stationary zeroing/gyro calibration from overriding it between images and wakes
the existing lidar matcher. Paired controls reduce stress pose RMSE from about 16 cm to 3.0 cm
with current camera/lidar and 2.8 cm with prospective depth. Correctly placed paint counts and
surface RGB improve while the ordinary route remains unchanged. Static-image, stale/local/
uncertain motion and real scan-matching controls guard the parked case. Stress surface outliers,
contact behavior, full phone verification and preference evidence remain open; the floor fitter
is still test-only. Details and `--legacy-stationary` reproduction are in point-painting.md.

Physical click-drive tests expose a tradeoff that remains unresolved: matched prior behavior
reaches 11/11 with two contacts; new full runs reach 10/11 then 11/11, both with three contacts.
The corner goal passes in isolation with both versions. Preserve these failures and unchanged
arrival/clearance gates; next work must address sequence-dependent parking and unseen low
obstacles rather than claim navigation is solved by the localization gain.

Recovery/known simulator reposition now clears the cached visual-motion hint as well as
image pairing. The navigation repeat reaches 11/11 with three contacts, but the corner still
needs four corrections. A new empty-flat MuJoCo diagnostic identifies a larger model mismatch:
the declared body pose is at the wheelbase midpoint while current bicycle integration assumes
the rear axle. Measured near-90-degree physical turns miss by 8-9 cm under the current equations,
versus 1.6-2.4 cm with the known midpoint offset. Next align the shared primitive/connector,
tracking/latency, VIO and fallback equations before claiming the parking issue is fixed. Keep
all normal fixtures and clearance/arrival gates; the empty world is an additional diagnostic.


## Midpoint integration and hardware-input validation

The production model now aligns the wheelbase-midpoint body origin across planning, tracking,
VIO, motion-history deskew, display prediction and kinematic fallback. Independent ICR geometry,
reverse connectors, camera projections and physical empty-flat controls verify the correction.
Paired lidar-only painting remains nearly unchanged; this is not a demonstrated colour gain.
Tight-turn speed is limited to 0.65 rad/s planned yaw while straight cruise is unchanged.

The former physical navigation test used measured simulator speed and simulated contact as
inputs. It is retained as an explicitly labelled diagnostic control. New `inputs=phone` uses
ESC-pulse SpeedCurve priors learned from scan fixes, IMU and selected range sensors, with no
contact signal or true pose supplied to SLAM. It still initializes known task start poses,
uses scripted survey waypoints, and does not reproduce Android/network/phone execution.
The first full run reaches 9/11 and exposes 1.67 m localization drift after a low-object stall;
it reports 37 contact-state entries totalling 1.78 s. Previous 11/11 runs therefore do not
establish encoder-free hardware performance. A tracking-loss stop now cancels autonomous goals,
searches, exploration and reverse recovery; it cannot claim to avoid the initial unknown rock.

Next work must resolve low-obstacle sensing/avoidance and encoder-free motion through stalls,
then pass current and prospective-front sensor suites and held-out routes using phone inputs.
Painting must retain trusted geometry under those disturbances. Detailed results and commands
are in [midpoint validation](midpoint-validation.md). Hardware runtime/calibration and user
preference evidence remain open; the objective is not complete.


After the loss stop and unusable-full-scan accounting, the phone-input suites reach 9/11
(current camera/lidar) and 10/11 (prospective front VL53L7CX), with zero counted wall/body
contacts in each. The low-object goal still stops on localization loss rather than arriving.
The current corner's adjusted stop is 15.3 cm from the requested goal, outside the unchanged
15 cm truth gate. Prospective loss is detected at 6.6 s / 12.3 cm pose error instead of letting
that sequence continue to metre-scale drift. These are incomplete navigation outcomes, not
completion. All-occupied-geometry scoring on the ordinary prospective painting replay finds
2,741/2,896 voxels within 4 cm and only one beyond 10 cm; visible scatter includes grid
quantization. Continue with low-obstacle/encoder-free localization and point presentation,
using both colour and complete-geometry scores rather than selected painted points alone.


## Fresh front-depth navigation evidence

The low-object failure has a concrete prospective-front improvement. Fresh measured ToF
obstacle-band hits now protect the next path immediately through a bounded 0.8-second
navigation overlay. This avoids waiting for old free evidence to be overcome in persistent
occupancy. It does not infer a floor, paint extra samples, alter the clearance margin or
change stored geometry. New cells trigger immediate path revalidation; floor/overhang,
expired, disabled-control, memory-cap and reset tests cover the guard.

With phone inputs, prospective camera/lidar/front now reaches 11/11 furniture goals (4.0 cm
mean final error, +2.0 cm worst conservative clearance) and 6/6 held-out goals (2.6 cm mean,
+5.8 cm worst clearance), with zero counted contacts in both. Current camera/lidar remains
9/11: no missing depth is invented. The low object still ends that route on tracking loss,
and an adjusted corner stop is 15.9 cm from the requested point. The scorer-only visibility
replay shows how late the side of rock-7 enters the front sensor's narrow view in the turn.

A separate map-loss bug is also fixed: footprint carving and front floor-height updates no
longer mutate the map at a lost pose. Occupancy/ground/default-height/version snapshots prove
the freeze, while an intercepted legacy-write control demonstrates the former corruption.
See midpoint-validation.md for artifacts and limitations. Next investigate encoder-free
visual/range localization and low-obstacle observation for the currently fitted sensors,
then broaden environment/noise/timing tests and real-phone/preference evidence. The overall
objective remains unachieved.


Broader noise validation contradicts treating the baseline front-depth success as robust:
new seeds reach 9/11 and 10/11, with the low-rock failure returning; one seed also loses
tracking on home. Held-out routes with another seed and 150 ms image delay pass 6/6. Depth
traces show the rock's visible shallow edge staying below the obstacle-height threshold.
Investigate supported local depth shape/coverage and floor-noise controls before lowering
that threshold. The real vehicle source currently times out, so continue synthetic work
without claiming hardware validation.

The [local floor-plane diagnostic](depth-plane-diagnostic.md) now tests that hypothesis.
A fresh current-source phone-input replay reaches all three targeted goals but still rolls
9.7° on the rock route. A depth-only plane improves some shallow-return detection, yet
retains false floor obstacles and can accept an entirely raised patch as floor. Its more
favorable historical result did not transfer cleanly to the fresh route. Keep this feature
experimental; production ground/obstacle thresholds and painting remain unchanged.

A distinct painting fix aligns renderer colour lookup to the map's actual 5x5x4 cm addresses,
including stored-height rounding and rolling-origin cache invalidation. Independent pixel
controls reproduce the old height-layer leak and pass after correction; map geometry and
ordinary painting scores remain unchanged. Noise generalization, current camera/lidar-only
capability, real phone costs/calibration and user preference remain open acceptance items.
