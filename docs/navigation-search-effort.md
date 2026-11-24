# Bounded search effort for difficult maneuvers

The measured-layout between-rocks failure was not proof of a blocked route. Its frozen
sensor-derived map contains a valid steering path, requiring about 95,208 Hybrid A*
expansions. The previous 30,000-expansion cap terminated each retry before finding it,
even when more CPU time was allowed, and ultimately reported unreachable.

Search now escalates only when time or node effort runs out: 90 ms / 30,000 expansions,
300 ms / 100,000 expansions, then at most 1,200 ms / 200,000 expansions. Each attempt
retains the 3 ms cooperative slice target. The truck remains stopped through search;
cancel/E-STOP still clears the job. Completed paths are revalidated against the current
map, map revision and stationary pose before motion. Exhausting the final effort allowance
reports “Route search limit — stopped,” rather than claiming no feasible path exists.
Exhausting the open set still follows the existing unreachable behavior.

The captured map fixture contains measured occupancy/risk, start/target and vehicle
parameters, with no simulator truth given to the planner. `tests/navigation_search_effort.cjs`
reproduces failure at the old node cap and finds the valid path through the real mapper's
retry sequence. Its minimum path clearance is 14.43 cm, above the required 13 cm; throttle
stays neutral through all search ticks, cancellation works, and an occupied separating wall
still cannot be crossed. A controlled terminal limit verifies the distinct stop outcome.
This is a desktop search check; physical phone time/memory and driving remain unproven.

An unchanged-source measured-layout rerun reaches all three targeted goals: 0.9, 3.9 and
2.8 cm final errors (2.5 cm mean), with zero counted body/wall contacts. Between-rocks
uses two direction changes; peak body roll is 8.3°, pitch 4.6°, and the geometric clearance
proxy reaches -2.9 cm. Artifact: `runs/measured-truck-navigation-escalation.json`.
That run takes a different sequence of short plans and does not itself exercise the larger
search allowance. The frozen-map regression supplies the direct evidence for escalation;
the route replay establishes only the combined current behavior in this seed/room.
