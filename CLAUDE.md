# HSMIBot — Robot / ROS 2

- Scope: edit this Robot repository only when authorized; Backend and FE are read-only unless separately authorized.
- This academic MVP uses one Raspberry Pi 5 robot with ROS 2 Humble, MQTT Gateway, Robot Agent, Nav2 and attached hardware. Prioritize small working changes over production-grade overengineering.
- Only Backend -> MQTT -> Gateway -> Robot Agent may request demo missions; terminal use is for bringup/status/diagnosis, not manual navigation goals.
- The default (repository) navigation map is `map_apartment_20261104`; FULL pins whichever map the hash-verified `active-map.json` registers. Classroom maps are legacy data or test fixtures only, never the default. Do not silently switch maps: the registered map changes only through the approved Mapping Studio Apply Map / Rollback flow (idle, immutable saved maps, START moved aside, new localization verification). Fixed START pose requires real measured coordinates and verified localization before any navigation, never a placeholder: neither (0,0,0) nor the test-only example `(1.2, -2.3)` in `start-pose.json.example` is a measured START.
- Never start real ROS/hardware/broker processes, move motors, bypass a safety gate, or grant live authorization unless the user separately approves the specific operation. Offline tests are preferred.
- Preserve motor DISARMED defaults, watchdog, cancellation, admission checks, geofence/localization requirements, and honest readiness reporting.
- Do not create nested Git repos/submodules. Preserve private evidence, credentials, unrelated changes, and untracked files (including `tructure"`).
- Use focused portable tests first; distinguish mock E2E, offline PASS and real hardware verification.
