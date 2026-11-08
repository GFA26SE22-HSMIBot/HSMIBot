from __future__ import annotations

import json

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from robot_agent.adapters.nav2_navigation import Nav2NavigationAdapter
from robot_agent.environment_topic import RosEnvironmentAdapter
from robot_agent.adapters.ros_camera import RosCameraAdapter
from robot_agent.adapters.vision_result import VisionResultAdapter
from robot_agent.adapters.face_recognition_result import FaceRecognitionResultAdapter
from robot_agent.adapters.motion_result import MotionResultAdapter
from robot_agent.adapters.text_command import TextCommandAdapter
from robot_agent.adapters.voice_command import WonderEchoVoiceAdapter
from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
from robot_agent.adapters.espeak_dynamic_tts import EspeakDynamicTTSAdapter
from robot_agent.adapters.notification import UnconfiguredNotificationAdapter
from robot_agent.request_pipeline import AgentRequestPipeline
from robot_agent.registry import StepRegistry
from robot_agent.steps.condition import ConditionStep
from robot_agent.steps.communicate import CommunicateStep
from robot_agent.steps.execute_action import ExecuteActionStep
from robot_agent.steps.navigate import NavigateStep
from robot_agent.steps.notify import NotifyStep
from robot_agent.steps.sense_and_detect import SenseAndDetectStep
from robot_agent.world_model import ZoneManager
from robot_agent.world_model import load_world_model


class RobotAgentNode(AgentRequestPipeline):
    """ROS 2 runtime node for executing workflow steps."""

    def __init__(self) -> None:
        """Create the workflow runtime and ROS interfaces."""
        super().__init__("robot_agent")

        self._navigation = Nav2NavigationAdapter()
        # The continuous monitor is the only serial owner. Legacy execution consumes its ROS cache.
        self._environment = RosEnvironmentAdapter(self)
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

        self._initialize_request_pipeline(registry)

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
