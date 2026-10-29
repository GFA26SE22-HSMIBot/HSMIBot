"""Non-motion step executor for the FULL Gateway: READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA.

It never registers NavigateStep and publishes only /full/effect_result; the FULL Gateway admits it by node
identity before sending any request. CAPTURE_MEDIA is only the Backend-reserved upload form (with media_id),
so this node never starts the MJPEG stream server.
"""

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
            from robot_agent.adapters.serial_environment import SerialEnvironmentAdapter
            from robot_agent.adapters.vision_result import VisionResultAdapter
            from robot_agent.adapters.wonderecho_preset_audio import WonderEchoPresetAudioAdapter
            from robot_agent.registry import StepRegistry
            from robot_agent.steps.execute_action import ExecuteActionStep
            from robot_agent.steps.sense_and_detect import SenseAndDetectStep
            self._environment = SerialEnvironmentAdapter()
            self._vision = VisionResultAdapter(self)
            self._face = VisionResultAdapter(self, topic='/robot_agent/vision/face_detections',
                                             model='scrfd_500m', detection_class='face', count_field='face_count')
            self._recognition = FaceRecognitionResultAdapter(self)
            self._motion = MotionResultAdapter(self)
            try:
                from robot_agent.adapters.wonderecho_i2c import WonderEchoI2C
                echo = WonderEchoI2C()
            except (ImportError, OSError) as exc:
                self.get_logger().warning(f'WonderEcho backend unavailable: {exc}')
                echo = None
            registry = StepRegistry()
            registry.register(SenseAndDetectStep(self._environment, vision=self._vision, face=self._face,
                                                 recognition=self._recognition, motion=self._motion))
            from robot_agent.adapters.media_upload import MediaUploader
            from robot_agent.adapters.ros_camera import RosCameraAdapter
            self._camera = RosCameraAdapter(self)
            try:
                uploader = MediaUploader.from_env()
            except (OSError, ValueError) as exc:
                self.get_logger().error(f'CAPTURE_MEDIA upload misconfigured: {exc}')
                uploader = None
            if uploader is None:
                self.get_logger().warning('CAPTURE_MEDIA unavailable: set HSMIBOT_MEDIA_UPLOAD_URL/ROBOT_ID/KEY')
            registry.register(ExecuteActionStep(self._camera, audio_adapter=WonderEchoPresetAudioAdapter(
                echo, dynamic_tts=EspeakDynamicTTSAdapter()), uploader=uploader))
            self._initialize_request_pipeline(registry)
            self.get_logger().info('Effects agent ready: READ_ENVIRONMENT, ANALYZE_VISION, PLAY_AUDIO, CAPTURE_MEDIA')

        def _decode_request(self, raw):
            return decode_request(raw)

        def _admission_error(self, payload, request):
            return admission_error(payload, request)

        def close(self):
            for adapter in (self._vision, self._face, self._recognition, self._motion, self._camera):
                adapter.close()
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
