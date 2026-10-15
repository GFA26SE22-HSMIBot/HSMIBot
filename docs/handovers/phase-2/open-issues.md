# Open issues and deferred work

| Status | Issue / next owner |
|---|---|
| BLOCKED | Production upload: Backend must confirm endpoint, proposed receipt/idempotency semantics, authentication provisioning, limits and retention. Mock development is complete independently. |
| BLOCKED | Production STREAM: Backend tailnet reachability and actual browser/session integration are unavailable. Confirm before selecting direct relay or outbound transport. |
| PROPOSED | Validate actual running Agent media/stream process overrides before enabling a production Gateway. Default-path bind persistence is verified; shell-specific overrides are not. |
| PROPOSED | Confirm deployed Gateway supervision, log rotation, quotas and bandwidth/resource budget. No production settings changed. |
| PROPOSED | Agree queue/idempotency retention and operator procedure before 10,000 tombstones/candidates or state high-water mark. No automatic eviction/deletion. |
| PROPOSED | Missing downtime events require genuine persisted evidence for association; local discovery cannot reconstruct original workflow metadata. Stronger durable event delivery requires approved integration work. |
| PROPOSED | DDS publishers are within the trusted ROS boundary. Deployment must restrict access to the ROS network/domain; application parsing does not authenticate ROS publishers. No firewall/SROS2 configuration was changed in this milestone. |
| PROPOSED | Durable callback journaling can wait for SQLite locks (one-second busy timeout) and disk sync. File/network upload runs outside the ingestion lock; hard realtime callback latency is not promised. |
| DEFERRED | Hardware regression, live upload and actual Backend/FE browser E2E require credentials, confirmed contracts, deployment review and explicit hardware approval. |
| DEFERRED | Media decoder validation/thumbnail/transcoding and private storage belong to Backend. Robot-side signature checks are not full media validation. |
| DEFERRED | M4 persistent WSS bridge, requests/results/cancellation/zone transport. Separate branch and milestone approval required. |
| DEFERRED | M5 maps/pose/path/zones, M6 mapping sessions, M7 enrollment/recognition synchronization, M8 natural voice. No code or detailed contracts authorized now. |

Exactly one robot is supported. Existing WonderEcho preset behavior is unchanged;
dynamic TTS synthesis is not proof of physical audio playback. No recognition
thresholds, biometric synchronization, motor controls, map activation, or new
world-model behavior are introduced.
