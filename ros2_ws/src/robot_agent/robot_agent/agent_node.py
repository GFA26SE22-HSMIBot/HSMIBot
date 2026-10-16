from __future__ import annotations

import json
import threading
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from robot_agent.adapters.nav2_navigation import Nav2NavigationAdapter
from robot_agent.adapters.serial_environment import SerialEnvironmentAdapter
from robot_agent.adapters.ros_camera import RosCameraAdapter
from robot_agent.adapters.vision_result import VisionResultAdapter
from robot_agent.adapters.face_recognition_result import FaceRecognitionResultAdapter
from robot_agent.adapters.motion_result import MotionResultAdapter
from robot_agent.adapters.text_command import TextCommandAdapter
from robot_agent.adapters.voice_command import WonderEchoVoiceAdapter
from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
from robot_agent.adapters.espeak_dynamic_tts import EspeakDynamicTTSAdapter
from robot_agent.adapters.notification import UnconfiguredNotificationAdapter
from robot_agent.dispatcher import WorkflowDispatcher
from robot_agent.models import StepRequest, StepResult, WorkflowContext
from robot_agent.registry import StepRegistry
from robot_agent.steps.condition import ConditionStep
from robot_agent.steps.communicate import CommunicateStep
from robot_agent.steps.execute_action import ExecuteActionStep
from robot_agent.steps.navigate import NavigateStep
from robot_agent.steps.notify import NotifyStep
from robot_agent.steps.sense_and_detect import SenseAndDetectStep
from robot_agent.world_model import ZoneManager
from robot_agent.world_model import load_world_model


class RobotAgentNode(Node):
    """ROS 2 runtime node for executing workflow steps."""

    def __init__(self) -> None:
        """Create the workflow runtime and ROS interfaces."""
        super().__init__("robot_agent")

        self._navigation = Nav2NavigationAdapter()
        self._environment = SerialEnvironmentAdapter()
        self._camera = RosCameraAdapter(self)
        self._vision = VisionResultAdapter(self)
        self._face = VisionResultAdapter(
            self, topic="/robot_agent/vision/face_detections",
            model="scrfd_500m", detection_class="face",
            count_field="face_count",
        )
        self._recognition = FaceRecognitionResultAdapter(self)
        self._motion = MotionResultAdapter(self)
        self._text_command = TextCommandAdapter(self)
        # Lazy import lets TEXT continue to work without optional I2C libs.
        try:
            from robot_agent.adapters.wonderecho_i2c import WonderEchoI2C
            self._wonderecho = WonderEchoI2C()
        except (ImportError, OSError) as exc:
            self.get_logger().warning(
                f"WonderEcho backend unavailable: {exc}"
            )
            self._wonderecho = None
        self._voice_command = WonderEchoVoiceAdapter(self._wonderecho)

        package_share = get_package_share_directory(
            "robot_agent"
        )
        world_model_config = (
            f"{package_share}/config/world_model.json"
        )

        self._world_model_store = load_world_model(
            world_model_config
        )
        self._zone_manager = ZoneManager(
            self._world_model_store
        )

        registry = StepRegistry()
        registry.register(
            NavigateStep(
                self._navigation,
                world_model_store=self._world_model_store,
                zone_manager=self._zone_manager,
            )
        )

        registry.register(
            SenseAndDetectStep(
                self._environment,
                vision=self._vision,
                face=self._face,
                recognition=self._recognition,
                motion=self._motion,
            )
        )

        registry.register(ConditionStep())
        registry.register(CommunicateStep(
            self._text_command, voice_adapter=self._voice_command
        ))
        registry.register(ExecuteActionStep(
            self._camera,
            audio_adapter=WonderEchoPresetAudioAdapter(
                self._wonderecho, dynamic_tts=EspeakDynamicTTSAdapter(),
            ),
        ))
        registry.register(NotifyStep(UnconfiguredNotificationAdapter()))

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
            "/robot_agent/step_result",
            10,
        )

        self._request_subscription = self.create_subscription(
            String,
            "/robot_agent/step_request",
            self._request_callback,
            10,
        )

        self._cancel_result_publisher = self.create_publisher(
            String,
            "/robot_agent/cancel_result",
            10,
        )

        self._cancel_subscription = self.create_subscription(
            String,
            "/robot_agent/cancel_request",
            self._cancel_callback,
            10,
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
        )

        self._current_zone_publisher = self.create_publisher(
            String,
            "/robot_agent/current_zone",
            10,
        )

        self._zone_timer = self.create_timer(
            0.5,
            self._update_current_zone,
        )

        self.get_logger().info(
            "Robot agent ready: listening on "
            "/robot_agent/step_request"
        )

    def close(self) -> None:
        """Stop workflow workers and release navigation resources."""
        self._vision.close()
        self._face.close()
        self._recognition.close()
        self._motion.close()
        self._text_command.close()
        self._voice_command.close()
        self._worker.shutdown(
            wait=True,
            cancel_futures=True,
        )
        self._environment.close()
        self._camera.close()
        self._navigation.close()

    def _update_current_zone(self) -> None:
        """Resolve and publish the robot semantic zone from TF."""
        try:
            transform = self._tf_buffer.lookup_transform(
                self._world_model_store.map.frame_id,
                "base_footprint",
                Time(),
                timeout=Duration(
                    seconds=0.1
                ),
            )
        except TransformException:
            return

        x = float(
            transform.transform.translation.x
        )
        y = float(
            transform.transform.translation.y
        )

        zone = self._zone_manager.update_pose(
            x=x,
            y=y,
        )

        payload = {
            "map_id": self._world_model_store.map.map_id,
            "zone_id": (
                zone.zone_id
                if zone is not None
                else None
            ),
            "zone_name": (
                zone.zone_name
                if zone is not None
                else None
            ),
            "x": x,
            "y": y,
        }

        message = String()
        message.data = json.dumps(
            payload,
            sort_keys=True,
        )

        self._current_zone_publisher.publish(
            message
        )

    def _request_callback(self, message: String) -> None:
        try:
            payload = json.loads(message.data)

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


def main(args=None) -> None:
    """Run the robot workflow agent node."""
    rclpy.init(args=args)

    node = RobotAgentNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
