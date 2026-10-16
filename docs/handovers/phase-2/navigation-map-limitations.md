# Navigation, occupancy and operational boundary — Web App v1 limits

Baseline `5813f4e` includes the saved `map_classroom_2` YAML/PGM and the existing
World Model. This document records decisions/evidence, not active map configuration.
No map file, World Model, Nav2 parameter, geofence or Gateway setting is changed.

## Available map and unresolved semantics

Saved map: [YAML](../../../ros2_ws/src/slam/maps/map_classroom_2.yaml) and
[PGM](../../../ros2_ws/src/slam/maps/map_classroom_2.pgm), 373 x 459 cells,
0.05 m/cell, origin [-7.89,-11.9,0]. A previously approved isolated standalone
Map Server check passed; that is static-file ROS verification, not localization,
navigation or physical telemetry E2E. The production active provider is not proven
by the file's existence. Navigation launch default `map_01` and World Model
`map_classroom_2` must be deliberately reconciled before deployment.

Current trinary YAML has negate=0, occupied_thresh=0.65, free_thresh=0.25.
The PGM contains 65,324 white-254, 6,093 black-0 and 99,790 gray-205 pixels.
Current loading classifies gray-205 as FREE: 165,114 free, 6,093 occupied, zero
unknown. Gray-205's intended semantics are **not finalized**. A separately audited
temporary free_thresh=0.19 candidate treats those pixels as UNKNOWN, but it is
not deployed or approved by this documentation. Do not silently recolor current
FREE OccupancyGrid cells as UNKNOWN in FE; show the actual provider's values and
identify the unresolved map-policy issue separately.

The raster represents a house. Black perimeter evidence has openings and an
irregular northeast side. LiDAR can see outside through openings, so external
areas can be FREE. Flood-fill connectivity cannot define the physical house or
authorized operating area. Interior obstacles/unknown candidates also exist;
neither the house interior nor an accepted polygon makes every cell traversable.

## Operator-reviewed draft, not deployed authorization enforcement

The operator has **visually accepted a draft operational boundary** and identified
T1–T4 as prohibited external areas. This is a review decision, not certification
of surveyed walls/physical clearance or approval to activate navigation. The
following coordinates retain the audit's map-frame reference points in metres:

| External target | x | y | Audit observation |
|---|---:|---:|---|
| T1 | -2.0 | -8.7 | FREE southern protrusion; prohibited |
| T2 | 6.5 | -3.1 | FREE southeast protrusion; prohibited |
| T3 | 2.0 | 9.4 | FREE northwest scan patch; prohibited |
| T4 | 4.6 | 9.5 | FREE northwest scan patch; prohibited |

The reviewed draft polygon A(-2.97,-6.48), B(10.18,2.15), C(5.74,8.96),
D(-7.41,0.30), closing A, is documentation-only geometry. Opening crossings and
irregular wall segments remain uncertain; no physical wall is inferred by closing
the authorization polygon. Existing zones/endpoints were geometrically inside
this draft, not proven physically safe. Temporary audit visualization/evidence
was kept outside Git; archive operator approval and a version/hash-bound survey
in a future safety branch before using geometry operationally.

The illustrative 0.50 m robot-centre inset is **not certified physical clearance**.
Measure footprint including attachments and account for localization error,
map/boundary uncertainty, raster discretization, tracking/stopping and orientation.
The configured 0.18 m radius and 0.30 m inflation do not establish those margins.

## Separate occupancy and authorization policies

Desired policy: reject UNKNOWN and OCCUPIED space, and reject outside the approved
operational boundary even when FREE. Changing free_thresh alone cannot enforce
containment. `allow_unknown:false` alone cannot prevent escape through FREE space.
The committed Nav2 configuration currently has global track_unknown_space=true,
Navfn allow_unknown=true, and no keepout filters. No enforcement of the reviewed
operational boundary is deployed. Existing semantic target-zone checks and
geometric patrol patterns are not a continuous geofence or a safety certificate.

A future approved safety branch must design separate keepout enforcement in both
global/local planning, preserve base-map unknown/occupied semantics, bind masks
to the actual map identity, and inhibit navigation when mask/coverage/TF/localization
validity is missing. Validate full path segments and swept footprint, smoothing,
controllers and recovery behaviors. Do not modify UNKNOWN to OCCUPIED in the
original raster merely to encode authorization. M5 only preserves/transports the
incoming OccupancyGrid; it does not enforce these navigation policies.

## Future isolated acceptance gate

Use temporary copies, synthetic TF and planner-only simulation in domain 199 before
any separately approved physical trial. Attempt routes from allowed interior
points through doors into T1/T2 and to all T1–T4 prohibited regions. Also test
interior UNKNOWN/OCCUPIED islands, diagonal/corner crossings, footprint rotations,
pose uncertainty, missing masks/TF, map mismatch, costmap reset and restart.
Acceptance requires zero accepted paths/swept footprints outside authorization
or through forbidden occupancy and explicit inhibition on invalid safety state.
Do not turn those scenarios into physical navigation tests without approval.

Autonomous zone coverage and realtime collision-avoidance enhancements belong to
a **future branch**. Existing ZIGZAG/WALL_FOLLOWING geometric paths, configured
Nav2 obstacle layers and successful mock tests are not certification of these
enhancements. M5 catalog staging remains STAGED_NOT_ACTIVE/activation BLOCKED.
Real robot pose/path coexistence, boundary enforcement and production BE/FE E2E
remain unverified. See [acceptance](integration-acceptance.md) and
[test evidence](test-evidence.md) for evidence classes and release gates.
