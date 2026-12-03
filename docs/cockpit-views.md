# Fused and split views

Desktop and mobile share the Fused / Split selector. Fused is the initial view, with the
camera picture on a sphere and no separate camera thumbnail. Split places the camera
beside the map, or above it on portrait screens. Split initially omits the sphere; the
projection-cone button at the map's lower-right corner toggles it and exposes its pressed
state and action through accessible labels. This preference survives a switch to Fused
and back. Fused always restores the sphere. V and gamepad Select toggle the same two views.

Sphere opacity is 85%, up from 45%. The existing projection-distance slider remains under
Layers. The sphere is a camera reference and does not add painted map geometry.

The Layers → 8×8 ToF zones option also controls circles on the sphere. Near returns draw
larger circles and distant returns smaller ones; distance numbers are removed from both
the camera pane and projection. The largest radius is capped at its projected zone cell.
The sphere composites circles into a separate display canvas, keeping the raw camera
used for point painting unchanged. Live overlays retain the existing 600 ms expiry.
`tests/tof_overlay_test.cjs` verifies monotonic radius and no text/geometry changes;
`tests/projection_tof_browser.cjs` verifies actual projection-layer toggling and the
separate raw/composited image sources.

The minimum map span is 0.35 m instead of 1.8 m. The separate 3D camera distance floor is
also reduced; otherwise lowering the zoom limit would have no visible effect. The default
following view keeps its existing wider span. At minimum zoom, the modeled truck occupies
about 39% of the shorter canvas dimension at the default orbit angle. A sphere 1.5 m away
can naturally lie outside the frame at this close zoom.

Car-heading Follow (including the gamepad profile) now aims ahead so the body's center
is about 70% down the canvas, leaving more room for the road ahead. Perspective, body
height and screen aspect determine the offset. Close zoom and shallow orbit angles limit
the shift to keep the truck's rear upper corners beyond the near clipping plane. The
camera target moves in world space, so navigation picking uses the same projection.
North-up Follow remains centered and manual panning remains free.
`tests/follow_camera_browser.cjs` exercises gamepad profile selection, 27 combinations of
screen shape, zoom and pitch, 2D headings, near-plane clearance and projection/picking
round trips. Screenshot: `runs/follow-camera-ahead.png`.

`tests/cockpit_views_browser.cjs` checks real desktop, landscape-phone and portrait-phone
layouts, no camera thumbnail in Fused, split geometry, projected defaults, corner toggling,
no drive goal from the toggle, remembered split preference, keyboard switching and close
zoom. Screenshots under `runs/view-*-*.png` were visually inspected. Existing cockpit
painting and navigation click/cancel/E-STOP checks also pass.

The older aggregate `mobiletest.html` relay harness did not complete in this headless
run (first its screenshot-bearing response exceeded the relay message bound, then a
response-less retry timed out). Its full gesture/drawer suite is not claimed as passing;
the direct desktop/phone layout, touch-button and keyboard checks above did pass.
