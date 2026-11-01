import unittest
from pathlib import Path


class ExecutionModeContractTests(unittest.TestCase):
    def test_gateway_keeps_real_graph_unless_mode_is_exactly_simulation(self):
        source = Path(__file__).resolve().parents[3] / 'robot_mqtt_gateway' / 'robot_mqtt_gateway' / 'full_ros.py'
        text = source.read_text()
        self.assertIn("os.environ.get('HSMIBOT_EXECUTION_MODE', 'real')", text)
        self.assertIn("return 'simulation' if value == 'simulation' else 'real'", text)
        self.assertIn("'sim_motor_bridge', 'sim_rrc'", text)
        self.assertIn("'minimal_motor_bridge', 'ros_robot_controller'", text)
        self.assertNotIn('graph_ready = True', text.replace('graph_ready=True', ''))
