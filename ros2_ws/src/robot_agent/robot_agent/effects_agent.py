"""Non-motion step executor for the FULL Gateway: READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA.

It never registers NavigateStep and publishes only /full/effect_result; the FULL Gateway admits it by node
identity before sending any request. CAPTURE_MEDIA is only the Backend-reserved upload form (with media_id);
STREAM is never admitted. Live view is separate from Missions: when HSMIBOT_STREAM_HOST is set, the node opens
the tailnet MJPEG listener at startup for the Backend relay, which must present the X-Robot-Camera-Key shared
secret. It publishes no ROS topic, so admission is unchanged.
PERSON_DETECTION with on_detect captures BEST_SHOT evidence (SCRFD face ranking only, never recognition) and
uploads it to the Backend-reserved media IDs; /full/effect_cancel (subscription only) stops such a capture.
"""

import json
import os

from robot_agent.isolated_wait import decode_request

EFFECTS = {('SENSE_AND_DETECT', 'READ_ENVIRONMENT'), ('SENSE_AND_DETECT', 'ANALYZE_VISION'),
           ('EXECUTE_ACTION', 'PLAY_AUDIO'), ('EXECUTE_ACTION', 'CAPTURE_MEDIA')}
PAYLOAD_FIELDS = {'workflow_id', 'step_id', 'type', 'action', 'params'}


def admission_error(payload, request):
    if set(payload) != PAYLOAD_FIELDS:
        return 'EFFECT_PAYLOAD_FIELDS_REJECTED'
    if (request.step_type, request.action) not in EFFECTS:
        return 'EFFECT_ACTION_REJECTED'
    if request.action == 'CAPTURE_MEDIA':
        from robot_agent.adapters.media_upload import capture_parameters
        try:
            capture_parameters(request.params)
        except ValueError:
            return 'EFFECT_ACTION_REJECTED'
    return None


def cancelled_step(raw):
    """The step_id of a Gateway effect cancel, or None for anything malformed."""
    try:
        value = json.loads(raw)
    except (TypeError, ValueError):
        return None
    step = value.get('step_id') if isinstance(value, dict) else None
    return step if isinstance(step, str) and step else None


def start_live_stream(camera, logger):
    """Opt-in live MJPEG for the Backend relay; a bad config is logged and never blocks other effects.

    Streaming-enabled with a missing or invalid shared secret fails closed: no listener opens, and
    Missions, CAPTURE_MEDIA and Vision keep running on the same camera subscription.
    """
    if not os.environ.get('HSMIBOT_STREAM_HOST', '').strip():
        logger.info('Live camera stream off: HSMIBOT_STREAM_HOST is not set')
        return False
    try:
        host, port = camera.serve_stream()
    except (OSError, ValueError, RuntimeError) as exc:
        logger.error(f'Live camera stream unavailable: {exc}')
        return False
    logger.info(f'Live camera MJPEG listener on http://{host}:{port}/stream')
    return True


def _node_class():
    # ROS and the shared pipeline import only when the node actually starts.
    from robot_agent.request_pipeline import AgentRequestPipeline

    class EffectsAgentNode(AgentRequestPipeline):
        REQUEST_TOPIC = '/full/effect_request'
        RESULT_TOPIC = '/full/effect_result'
        CANCEL_REQUEST_TOPIC = None
        CANCEL_RESULT_TOPIC = None

        def __init__(self):
            super().__init__('robot_agent_effects', enable_rosout=False, start_parameter_services=False)
            from robot_agent.adapters.espeak_dynamic_tts import EspeakDynamicTTSAdapter
            from robot_agent.adapters.face_recognition_result import FaceRecognitionResultAdapter
            from robot_agent.adapters.motion_result import MotionResultAdapter
            from robot_agent.environment_topic import RosEnvironmentAdapter
            from robot_agent.adapters.vision_result import VisionResultAdapter
            from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
            from robot_agent.registry import StepRegistry
            from robot_agent.steps.execute_action import ExecuteActionStep
            from robot_agent.steps.sense_and_detect import SenseAndDetectStep
            self._environment = RosEnvironmentAdapter(self)
            self._vision = VisionResultAdapter(self)
            self._face = VisionResultAdapter(self, topic='/robot_agent/vision/face_detections',
                                             model='scrfd_500m', detection_class='face', count_field='face_count')
            self._recognition = FaceRecognitionResultAdapter(self)
            self._motion = MotionResultAdapter(self)
            from robot_agent.adapters.face_detector_client import FaceDetectorClient
            from robot_agent.adapters.media_upload import MediaUploader
            from robot_agent.adapters.ros_camera import RosCameraAdapter
            from robot_agent.evidence_capture import EvidenceCapture, EvidencePolicy
            self._camera = RosCameraAdapter(self)
            start_live_stream(self._camera, self.get_logger())
            self._ir_camera = None
            if os.environ.get('HSMIBOT_IR_STREAM_ENABLED', 'false') == 'true':
                try:
                    host, _ = self._camera._stream_address()
                    secret = self._camera._stream_secret()
                    port = int(os.environ.get('HSMIBOT_IR_STREAM_PORT', '8082'))
                    if not 1024 <= port <= 65535 or port == self._camera._stream_address()[1]:
                        raise ValueError('IR stream port must differ from RGB and be 1024..65535')
                    ir = RosCameraAdapter(self, topic='/aurora/ir/image_raw')
                    try:
                        ir.serve_stream_at(host, secret, port)
                    except Exception:
                        ir.close()
                        raise
                    self._ir_camera = ir
                    self.get_logger().info(f'IR MJPEG listener on http://{host}:{port}/stream')
                except (OSError, ValueError, RuntimeError) as exc:
                    self.get_logger().error(f'IR stream unavailable: {exc}')
            try:
                uploader = MediaUploader.from_env()
            except (OSError, ValueError) as exc:
                self.get_logger().error(f'CAPTURE_MEDIA upload misconfigured: {exc}')
                uploader = None
            if uploader is None:
                self.get_logger().warning('CAPTURE_MEDIA unavailable: set HSMIBOT_MEDIA_UPLOAD_URL/ROBOT_ID/KEY')
            self._faces = None
            try:
                self._faces = FaceDetectorClient()
                self._evidence = EvidenceCapture(self._camera, self._vision, self._faces, uploader,
                                                 EvidencePolicy.from_env())
            except ValueError as exc:
                self.get_logger().error(f'Person evidence capture misconfigured: {exc}')
                self._evidence = None
            try:
                from robot_agent.adapters.wonderecho_i2c import WonderEchoI2C
                echo = WonderEchoI2C()
            except (ImportError, OSError) as exc:
                self.get_logger().warning(f'WonderEcho backend unavailable: {exc}')
                echo = None
            registry = StepRegistry()
            self._sensing = SenseAndDetectStep(self._environment, vision=self._vision, face=self._face,
                                               recognition=self._recognition, motion=self._motion,
                                               evidence=self._evidence)
            registry.register(self._sensing)
            registry.register(ExecuteActionStep(self._camera, audio_adapter=WonderEchoPresetAudioAdapter(
                echo, dynamic_tts=EspeakDynamicTTSAdapter()), uploader=uploader))
            self._initialize_request_pipeline(registry)
            from std_msgs.msg import String
            self._effect_cancel = self.create_subscription(String, '/full/effect_cancel',
                                                           self._on_effect_cancel, 10)
            self.get_logger().info('Effects agent ready: READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA')

        def _on_effect_cancel(self, message):
            step = cancelled_step(message.data)
            if step is None:
                return
            if self._evidence is not None and self._evidence.cancel(step):
                self.get_logger().info(f'Evidence capture canceled for step {step}')
            # READ_ENVIRONMENT sampling stops too; the continuous environment monitor is a separate
            # node and is never stopped by a Workflow cancel.
            if self._sensing.cancel(step):
                self.get_logger().info(f'Environment sampling canceled for step {step}')

        def _decode_request(self, raw):
            return decode_request(raw)

        def _admission_error(self, payload, request):
            return admission_error(payload, request)

        def close(self):
            for adapter in (self._vision, self._face, self._recognition, self._motion,
                            self._camera, self._ir_camera):
                if adapter is not None:
                    adapter.close()
            if self._faces is not None:
                self._faces.close()
            self._worker.shutdown(wait=True, cancel_futures=True)
            self._environment.close()

    return EffectsAgentNode


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = None
    try:
        node = _node_class()()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
