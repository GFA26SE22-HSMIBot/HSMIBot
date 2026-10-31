---
paths:
  - "**/*.py"
---
# ROS 2 / Python — file-scoped rule

- Follow existing rclpy node, launch, parameter, adapter and error-handling patterns.
- Reuse ROS topics, message formats, request/result semantics and lifecycle conventions.
- Keep hardware construction and side effects out of import-time or offline-test paths.
- Handle timeout, cancellation and device failures explicitly; never simulate success for an unavailable capability.
- Verify with focused offline tests unless a specific live test is approved.
