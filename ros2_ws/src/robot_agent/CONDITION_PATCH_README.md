# HSMIBot CONDITION patch

Base: user-provided `hsmibot-robot-agent-source.zip` (Oct 13, 2026).

Modified:
- `robot_agent/agent_node.py`: import and register `ConditionStep`.

Added:
- `robot_agent/steps/condition.py`: `CHECK_IF` and `WAIT`.
- `test/test_condition.py`: 24 tests.

Contract:
- CHECK_IF requires `left_operand`, `operator`, `right_operand`, `on_true`, `on_false`.
- `left_operand`: workflow data key (`smoke`, `data.smoke`) or previous step output (`steps.<step_id>.output.<field>`).
- CHECK_IF output: `action`, `condition_met` (bool), `next_step_id` (string). The workflow executor must honor this result; Robot Agent does NOT automatically jump to the next step.
- WAIT requires positive integer `duration_seconds`, optional `reason` from CAMERA_STABILIZATION / USER_INSPECTION / DELAY. Blocking wait has no cancellation integration in this version.
- Branch ID existence validation must be performed by Backend/Workflow Executor with workflow graph, not by Robot Agent.

Verification performed in standalone environment:
`PYTHONPATH=. pytest -q test/test_condition.py` => 24 passed.

Not performed: full ROS2 / colcon regression (rclpy and ROS2 environment unavailable here). Run on Pi container before commit.
