# Gentle side proximity steering

Assisted manual driving now adds a small steering pressure away from close side obstacles.
It uses the same fresh body-relative lidar and side ToF points as proximity warnings. The
pressure starts within 20 cm of the body and smoothly increases toward 2.5 cm clearance.
Left/right pressures cancel in a centred corridor. The target is filtered with a 150 ms
time constant and limited to 18% of the normalized steering range before driver blending.

Driver steering fades the correction by `(1 - abs(stick))²`: moderate counter-steer wins,
and both full-lock endpoints remain exactly available. The effect reverses with reverse
travel, does not turn the wheels at a stop, and clears when no fresh proximity points remain.
It shares the existing Assisted switch, so disabling Assisted restores raw commands.
Autonomous steering is not modified by this manual input assist.

Obstacle speed limiting checks the corrected steering arc. That arc now uses the truck's
wheelbase-midpoint reference, including its lateral movement when turning, instead of a
rear-axle-only trajectory. Existing obstacle stops and firmware reflex behavior remain.

`tests/side_steering_test.cjs` checks both sides, balanced/far walls, reverse, full lock,
counter-steer, stopped input, expired observations, gentle engagement and the corrected
stopping arc. An independent synthetic wall sensor gives a 4.5 cm minimum body gap during
a gentle inward request that touches the wall without steering assistance. This is an
ideal kinematic experiment, not a physical collision-rate measurement.

`tests/phone_side_steering.cjs` runs the actual mapper on an isolated relay with fake phone
telemetry/IMU and a decoded fake motor receiver. It verifies left/right push on the wire,
counter-steer, full lock, telemetry expiry and no correction at zero requested speed.
No physical vehicle is connected.
