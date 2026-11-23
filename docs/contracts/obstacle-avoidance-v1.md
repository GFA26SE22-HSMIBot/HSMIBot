# Obstacle avoidance policy v1 (MVP)

See Backend [obstacle-avoidance-v1](../../../BE-HSMIBot/docs/integration/obstacle-avoidance-v1.md) for the full policy.

Robot Gateway behaviour:

- Blocked wait **15 s**, max **2** retries after a Nav2 abort.
- Errors: `PATH_BLOCKED`, `PATROL_ALL_BLOCKED`, `STUCK_NO_ESCAPE`.
- Patrol stop optional `status`: `REACHED` | `SKIPPED_BLOCKED`.
