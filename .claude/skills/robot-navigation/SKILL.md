---
name: robot-navigation
description: Use for HSMIBot Nav2, AMCL, TF, localization, map, start pose, costmap, geofence, obstacle avoidance or motor navigation readiness tasks.
---
# Robot navigation review / implementation

1. Inspect current launch/config/TF and the actual robot footprint; do not assume map, offsets, motor state or physical pose.
2. Keep `map_apartment_20261104` as default unless explicitly changed; classroom maps are legacy data or test fixtures only. Treat UNKNOWN occupancy separately from outside an approved geofence.
3. Fixed START pose is valid only after physical placement and localization checks in the current session; never invent coordinates. The example `(1.2, -2.3)` is test data, never a measured START.
4. Keep motion fail-closed: motor DISARMED by default, watchdog/lease/cancel preserved, and no terminal-origin mission goals.
5. Start with read-only analysis and offline tests. A live navigation test needs **separate explicit approval** and a physical emergency cutoff.
6. Report readiness per subsystem and distinguish planner-only success from real powered navigation.
