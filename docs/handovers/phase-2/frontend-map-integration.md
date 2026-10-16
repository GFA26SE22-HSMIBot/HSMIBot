# Frontend 2D map dashboard — PROPOSED

No FE dashboard or actual BE map storage is implemented here. FE uses authenticated
BE application APIs/events only, never ROS, robot credentials or a second robot
socket. Existing media/workflow APIs remain unchanged. BE must agree application
route names/auth/cache policy; no production URL is specified by this milestone.
The [map extension contract](map-zone-contract.md) and linked exact schema/examples
define robot-side payloads; BE projects authorized data to FE.

## Dashboard and Backend responsibilities

BE stores complete versioned snapshots/geometry/checksums and long-term catalogs;
acknowledges chunks/final commit durably; projects latest pose/localization/path/
trail/current-zone with observation/receipt times; expires connection freshness;
serves bounded authorized snapshot bytes or a derivative raster + exact geometry.
FE must not assemble a half-transferred version as an active map. Agree immutable
version-keyed cache and atomic map/overlay switching. Keep map_id, snapshot_hash and
semantic catalog map_version separate in all requests/state.

Dashboard requirements: occupancy layer; robot marker/heading; distinct planned
route and historical trail; localization and connection freshness; existing current
zone; zone polygons/restrictions and endpoints; view/version selector; editor draft
state and conflict reporting. Missing localization hides/degrades the live marker,
never moves it to (0,0) or odom coordinates. An old LIVE packet becomes stale after
receipt timeout/offline state; use agreed BE policy, not ROS/UTC subtraction.

Map snapshot metadata identifies the configured semantic binding as UNVERIFIED;
do not imply observed grid hash proves World Model identity. BE/operator must confirm
deployment binding. A cached snapshot's old observed_at is not live-map evidence.
Localization AVAILABLE means fresh TF only, no confidence/covariance or navigation
safety proof. Planned path can be LIVE/STALE/EMPTY/UNAVAILABLE; actual trail is a
separate sampled series with gaps/resets and finite retention. Do not animate a
planned route as actual robot movement or join trail segments after localization loss.

## Exact grid/world/screen transformation

OccupancyGrid data index is `j*width+i`, columns i increasing local +X, rows j
increasing local +Y. Each cell spans resolution r meters. -1 (transferred uint8 255)
is unknown; 0 free, 100 occupied, 1..99 intermediate probability. Preserve unknown
as a distinct color/alpha; do not draw it as traversable free space. PGM trinary
thresholds were applied by the ROS provider and are not reapplied to these bytes.

Let origin translation be (ox,oy), planar origin yaw θ from its quaternion, map
height H. The **center** of cell (i,j) in map/world coordinates is:

```text
u = (i + 0.5) * r
v = (j + 0.5) * r
x = ox + cos(θ)*u - sin(θ)*v
y = oy + sin(θ)*u + cos(θ)*v
```

For a world point, with dx=x-ox, dy=y-oy, continuous grid coordinates are:

```text
gx = ( cos(θ)*dx + sin(θ)*dy) / r
gy = (-sin(θ)*dx + cos(θ)*dy) / r
screen_x = gx
screen_y = H - gy
```

This is before zoom/pan/optional view rotation. Canvas/image rows increase downward:
draw cell row j at image row `H-1-j`; cell center becomes (i+.5,H-j-.5). Never flip
Y twice. For robot yaw ψ (map radians CCW), the heading vector in this grid-oriented
screen is `(cos(ψ-θ), -sin(ψ-θ))`. Apply the same view transform to all overlays.
Quaternions are normalized/validated; nonplanar maps are rejected by current 2D
adapter, not flattened silently. θ need not be zero even though one stored fixture
has zero origin yaw. Test rotated origins, negative world coordinates and cell edges.

For editor clicks first invert the canvas pan/zoom/view transform, then use
gx=screen_x, gy=H-screen_y and the forward origin rotation/translation with
u=gx*r, v=gy*r. Click coordinates are continuous; do not add the cell-center .5 a
second time. Persist only map-frame meters and radians with exact map identity/
versions. Browser pixels, canvas dimensions or display DPI are never authoritative
zone/endpoint coordinates. BE repeats validation; FE checks are usability only.

## Zone/endpoint editing and map switching

BE owns drafts and persistent versions. Display local active export separately from
BE desired/staged revisions. Polygon editor needs simple nondegenerate boundaries,
unique vertices, closure presentation, drag/undo, numeric world-coordinate inputs
and explicit map/frame/version. Endpoint editor uses position_x/y (meters), orientation
(radians), tolerance (>0 meters), semantic type/ID. Preserve existing restrictions,
speed_limit, allowed_robot, priority, status, endpoint-group sequence/required fields.
Do not silently discard fields the editor does not render.

Submit drafts to an agreed BE application API with expected version/hash and an
idempotent request ID; BE may forward world.catalog.stage after authorization.
Schema-valid or STAGED_NOT_ACTIVE responses mean **pending / not applied**. Show
activation BLOCKED; do not show a green "robot updated" state. The current robot
implements no map/zone activation, localization reset or safe active-store rewrite.
Restricted-zone shading does not guarantee the robot navigation policy enforces it.

Map selector changes the viewed BE version only. Clear/hide overlays whose map_id/
snapshot_hash does not match; do not auto-reproject old trails onto a new raster.
Version conflicts require refetch/review/rebase of the user draft, never blind
overwrite or automatic retry with changed versions. FE/backend activation controls
remain disabled until a separate contract and operational approval exists.

## Acceptance additions

Extend the existing staged integration-acceptance plan with synthetic rotated map
fixtures, unknown cells, heading quadrants, stale/absent TF, empty/stale paths,
map-version switch during transfer, catalog duplicate/stale/conflict, BE restart
mid-chunks, lost final ACK and disconnected FE. Verify both mathematical coordinates
and actual browser pixels. Start with mock sources and isolated domain 199; actual
robot map/dashboard/hardware validation requires separately approved E2E.
