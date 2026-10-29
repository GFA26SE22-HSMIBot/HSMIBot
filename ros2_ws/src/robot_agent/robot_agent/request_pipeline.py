"""Shared Agent request/result pipeline; no optional hardware adapter imports."""

from __future__ import annotations

import json
import threading
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, Optional

from rclpy.node import Node
from std_msgs.msg import String

from robot_agent.dispatcher import WorkflowDispatcher
from robot_agent.models import StepRequest, StepResult, WorkflowContext


class AgentRequestPipeline(Node):
    """Single-step serialization, correlation, deduplication and cancellation."""

    REQUEST_TOPIC = "/robot_agent/step_request"
    RESULT_TOPIC = "/robot_agent/step_result"
    # None disables the cancel request/result pair for a subclass without cancellable steps.
    CANCEL_REQUEST_TOPIC = "/robot_agent/cancel_request"
    CANCEL_RESULT_TOPIC = "/robot_agent/cancel_result"

    def _initialize_request_pipeline(self, registry) -> None:
        self._dispatcher = WorkflowDispatcher(registry)

        self._contexts: Dict[str, WorkflowContext] = {}

        self._state_lock = threading.Lock()
        self._active_step_id: Optional[str] = None
        self._active_workflow_id: Optional[str] = None
        self._active_step_type: Optional[str] = None
        self._active_communicate_input_type: Optional[str] = None
        self._completed_steps: Dict[str, set[str]] = {}

        # Execute only one workflow step at a time for now.
        # This prevents overlapping navigation commands.
        self._worker = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="robot-agent-worker",
        )

        self._result_publisher = self.create_publisher(
            String,
            self.RESULT_TOPIC,
            10,
        )

        self._request_subscription = self.create_subscription(
            String,
            self.REQUEST_TOPIC,
            self._request_callback,
            10,
        )

        if self.CANCEL_RESULT_TOPIC is not None:
            self._cancel_result_publisher = self.create_publisher(
                String,
                self.CANCEL_RESULT_TOPIC,
                10,
            )

        if self.CANCEL_REQUEST_TOPIC is not None:
            self._cancel_subscription = self.create_subscription(
                String,
                self.CANCEL_REQUEST_TOPIC,
                self._cancel_callback,
                10,
            )

    def _decode_request(self, raw):
        return json.loads(raw)

    def _admission_error(self, payload, request):
        # Normal Agent retains its existing dispatch rules.
        return None

    def _request_callback(self, message: String) -> None:
        try:
            payload = self._decode_request(message.data)

            if not isinstance(payload, dict):
                raise ValueError(
                    "Workflow request must be a JSON object"
                )

            workflow_id = payload.get(
                "workflow_id",
                "default",
            )

            if (
                not isinstance(workflow_id, str)
                or not workflow_id.strip()
            ):
                raise ValueError(
                    "workflow_id must be a non-empty string"
                )

            request = StepRequest.from_dict(payload)
            workflow_id = workflow_id.strip()
            rejection = self._admission_error(payload, request)
            if rejection is not None:
                self._publish_result(
                    workflow_id=workflow_id,
                    result=StepResult.failure(request.step_id, rejection),
                )
                return

        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().error(
                f"Invalid workflow request: {exc}"
            )
            self._publish_error(
                error=str(exc),
            )
            return

        duplicate = False
        active_step_id = None

        with self._state_lock:
            completed_step_ids = self._completed_steps.get(
                workflow_id,
                set(),
            )

            if request.step_id in completed_step_ids:
                duplicate = True
            elif self._active_step_id is not None:
                active_step_id = self._active_step_id
            else:
                self._active_step_id = request.step_id
                self._active_workflow_id = workflow_id
                self._active_step_type = request.step_type
                self._active_communicate_input_type = (
                    request.params.get("input_type")
                    if request.step_type == "COMMUNICATE"
                    and isinstance(request.params, dict) else None
                )

        if duplicate:
            result = StepResult.failure(
                step_id=request.step_id,
                error=(
                    f"Step '{request.step_id}' has already completed "
                    f"in workflow '{workflow_id}'"
                ),
            )

            self._publish_result(
                workflow_id=workflow_id,
                result=result,
            )

            self.get_logger().warning(
                f"Rejected duplicate step '{request.step_id}' "
                f"for workflow '{workflow_id}'"
            )
            return

        if active_step_id is not None:
            result = StepResult.failure(
                step_id=request.step_id,
                error=(
                    "Robot agent is busy executing step "
                    f"'{active_step_id}'"
                ),
            )

            self._publish_result(
                workflow_id=workflow_id,
                result=result,
            )

            self.get_logger().warning(
                f"Rejected step '{request.step_id}': "
                f"busy with '{active_step_id}'"
            )
            return

        self.get_logger().info(
            f"Accepted step '{request.step_id}' "
            f"for workflow '{workflow_id}'"
        )

        if request.step_type == "COMMUNICATE":
            input_type = (request.params.get("input_type")
                          if isinstance(request.params, dict) else None)
            if input_type == "TEXT":
                self._text_command.prepare()
            elif input_type == "VOICE":
                self._voice_command.prepare()

        self._worker.submit(
            self._execute_step,
            workflow_id,
            request,
        )

    def _cancel_callback(self, message: String) -> None:
        try:
            payload = json.loads(message.data)

            if not isinstance(payload, dict):
                raise ValueError(
                    "Cancel request must be a JSON object"
                )

            workflow_id = payload.get("workflow_id")
            step_id = payload.get("step_id")

            if (
                not isinstance(workflow_id, str)
                or not workflow_id.strip()
            ):
                raise ValueError(
                    "workflow_id must be a non-empty string"
                )

            if not isinstance(step_id, str) or not step_id.strip():
                raise ValueError(
                    "step_id must be a non-empty string"
                )

            workflow_id = workflow_id.strip()
            step_id = step_id.strip()

        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._publish_cancel_result(
                workflow_id=None,
                step_id=None,
                success=False,
                message=str(exc),
                data={},
            )
            return

        with self._state_lock:
            active_workflow_id = self._active_workflow_id
            active_step_id = self._active_step_id
            active_step_type = self._active_step_type
            active_input_type = self._active_communicate_input_type

        if active_step_id is None:
            self._publish_cancel_result(
                workflow_id=workflow_id,
                step_id=step_id,
                success=False,
                message="Robot agent has no active step",
                data={},
            )
            return

        if (
            active_workflow_id != workflow_id
            or active_step_id != step_id
        ):
            self._publish_cancel_result(
                workflow_id=workflow_id,
                step_id=step_id,
                success=False,
                message=(
                    "Cancel request does not match active step "
                    f"'{active_workflow_id}/{active_step_id}'"
                ),
                data={},
            )
            return

        if active_step_type == "COMMUNICATE":
            adapter = (self._voice_command if active_input_type == "VOICE"
                       else self._text_command)
            accepted = adapter.cancel_pending()
            modality = "VOICE" if active_input_type == "VOICE" else "TEXT"
            self._publish_cancel_result(
                workflow_id=workflow_id, step_id=step_id,
                success=accepted,
                message=(f"{modality} command cancellation requested" if accepted
                         else f"No pending {modality} command to cancel"),
                data={},
            )
            return

        if active_step_type not in (None, "NAVIGATE"):
            self._publish_cancel_result(
                workflow_id=workflow_id, step_id=step_id,
                success=False,
                message="Cancellation is not supported for this step type",
                data={},
            )
            return

        result = self._navigation.cancel_current_goal()

        self._publish_cancel_result(
            workflow_id=workflow_id,
            step_id=step_id,
            success=result.success,
            message=result.message,
            data=result.data,
        )

        if result.success:
            self.get_logger().warning(
                f"Cancel requested for step '{step_id}'"
            )

    def _execute_step(
        self,
        workflow_id: str,
        request: StepRequest,
    ) -> None:
        context = self._contexts.setdefault(
            workflow_id,
            WorkflowContext(
                workflow_id=workflow_id,
            ),
        )

        self.get_logger().info(
            f"Executing step '{request.step_id}': "
            f"{request.step_type}/{request.action}"
        )

        try:
            result = self._dispatcher.dispatch(
                request=request,
                context=context,
            )

            if request.step_type == "COMMUNICATE":
                self._text_command.finish_pending()
                self._voice_command.finish_pending()

            with self._state_lock:
                self._completed_steps.setdefault(
                    workflow_id,
                    set(),
                ).add(request.step_id)
                self._active_step_id = None
                self._active_workflow_id = None
                self._active_step_type = None
                self._active_communicate_input_type = None

            self._publish_result(
                workflow_id=workflow_id,
                result=result,
            )

            self.get_logger().info(
                f"Step '{request.step_id}' finished "
                f"with status {result.status.value}"
            )
        finally:
            with self._state_lock:
                if (
                    self._active_workflow_id == workflow_id
                    and self._active_step_id == request.step_id
                ):
                    if request.step_type == "COMMUNICATE":
                        self._text_command.finish_pending()
                        self._voice_command.finish_pending()
                    self._active_step_id = None
                    self._active_workflow_id = None
                    self._active_step_type = None
                    self._active_communicate_input_type = None

    def _publish_cancel_result(
        self,
        workflow_id: Optional[str],
        step_id: Optional[str],
        success: bool,
        message: str,
        data: Dict,
    ) -> None:
        payload = {
            "workflow_id": workflow_id,
            "step_id": step_id,
            "success": success,
            "message": message,
            "data": data,
        }

        ros_message = String()
        ros_message.data = json.dumps(
            payload,
            separators=(",", ":"),
        )

        self._cancel_result_publisher.publish(ros_message)

    def _publish_result(
        self,
        workflow_id: str,
        result: StepResult,
    ) -> None:
        payload = {
            "workflow_id": workflow_id,
            **result.to_dict(),
        }

        message = String()
        message.data = json.dumps(
            payload,
            separators=(",", ":"),
        )

        self._result_publisher.publish(message)

    def _publish_error(self, error: str) -> None:
        payload = {
            "workflow_id": None,
            "step_id": None,
            "status": "FAILED",
            "output": {},
            "error": error,
        }

        message = String()
        message.data = json.dumps(
            payload,
            separators=(",", ":"),
        )

        self._result_publisher.publish(message)
