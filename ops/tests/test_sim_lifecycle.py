"""SIM workstation lifecycle: VPS MQTT v2, no REAL motors, no Gazebo-only topics."""

import os
import signal
import subprocess
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'ops/sim/hsmibot-sim.sh'
LAUNCH = ROOT / 'ros2_ws/src/simulations/hsmibot_gazebo/launch/hsmibot_gz_full.launch.py'
PROCESSES = ROOT / 'ops/sim/sim_processes.py'


class SimLifecycleTests(unittest.TestCase):
    def test_script_parses_and_is_executable(self):
        subprocess.run(['bash', '-n', str(SCRIPT)], check=True)
        self.assertTrue(os.access(SCRIPT, os.X_OK))

    def test_script_uses_existing_robot_principal_without_arming_pi_motors(self):
        text = SCRIPT.read_text()
        self.assertIn('HSMIBOT_FULL_CONFIG', text)
        self.assertIn('hsmibot-robot', text)
        self.assertIn('HSMIBOT_EXECUTION_MODE=simulation', text)
        self.assertNotIn('HSMIBOT_FULL_LIVE_APPROVED', text)
        self.assertNotIn('ros_robot_controller.launch', text)
        self.assertNotIn('/robot_agent/step_request', text)

    def test_check_fails_closed_without_full_config(self):
        env = os.environ.copy()
        env.pop('HSMIBOT_FULL_CONFIG', None)
        env.pop('HSMIBOT_SIM_MQTT_LOOPBACK', None)
        proc = subprocess.run([str(SCRIPT), 'check'], env=env, capture_output=True, text=True)
        self.assertEqual(proc.returncode, 2)
        self.assertIn('HSMIBOT_FULL_CONFIG', proc.stderr)

    def test_full_launch_stays_on_mqtt_v2(self):
        text = LAUNCH.read_text()
        example = (ROOT / 'ops/mqtt/gateway.full.json.example').read_text()
        self.assertIn('"topic_prefix": "hsmibot/v2"', example)
        self.assertIn('"client_id": "hsmibot-robot"', example)
        self.assertIn('HSMIBOT_FULL_CONFIG', text)
        self.assertNotIn('/robot_agent/step_request', text)

    def test_stop_does_not_use_broad_process_names(self):
        text = SCRIPT.read_text()
        self.assertNotIn('pkill', text)
        self.assertIn('setsid', text)
        self.assertIn('processes: CLEAN', text)
        self.assertIn('HSMIBOT_GZ_HEADLESS', text)


class SimProcessMatchTests(unittest.TestCase):
    def setUp(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location('sim_processes', PROCESSES)
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)

    def test_direct_sim_commands_match_without_env(self):
        self.assertTrue(self.mod.is_sim_process(
            'ruby /usr/bin/ign gazebo -s -r /opt/hsmibot/classroom.sdf', b''))
        self.assertTrue(self.mod.is_sim_process(
            '/opt/hsmibot/lib/hsmibot_gazebo/sim_motor_bridge', b''))

    def test_shared_ros_executables_require_simulation_mode(self):
        command = '/opt/ros/humble/lib/rclcpp_components/component_container_isolated'
        self.assertFalse(self.mod.is_sim_process(command, b''))
        self.assertTrue(self.mod.is_sim_process(
            command, b'HSMIBOT_EXECUTION_MODE=simulation\x00'))
        self.assertFalse(self.mod.is_sim_process(
            'python3 -m robot_mqtt_gateway.full_runtime --run-full-navigation', b''))

    def test_stop_script_is_not_a_sim_process(self):
        self.assertFalse(self.mod.is_sim_process(
            'bash ops/sim/hsmibot-sim.sh stop', b'HSMIBOT_EXECUTION_MODE=simulation'))


class SimStopTests(unittest.TestCase):
    def test_stop_reaps_a_term_ignoring_session(self):
        live = subprocess.run(['python3', '-B', str(PROCESSES)], capture_output=True, text=True, check=False)
        if live.stdout.strip():
            self.skipTest('a simulation stack is already running')
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            binary = root / 'sim_motor_bridge'
            binary.write_text(textwrap.dedent('''\
                #!/bin/bash
                trap "" TERM
                sleep 120
            '''))
            binary.chmod(0o755)
            pid_file = root / 'launch.pid'
            log_file = root / 'launch.log'
            proc = subprocess.run(
                ['bash', '-c', textwrap.dedent(f'''\
                    source "{SCRIPT}"
                    PID_FILE="{pid_file}"
                    LOG_FILE="{log_file}"
                    setsid "{binary}" </dev/null >"$LOG_FILE" 2>&1 &
                    echo $! >"$PID_FILE"
                    sleep 0.3
                    stop
                ''')],
                capture_output=True, text=True, check=False)
            self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)
            self.assertIn('stopped', proc.stdout)
            time.sleep(0.2)
            listed = subprocess.run(['python3', '-B', str(PROCESSES)], capture_output=True, text=True, check=False)
            self.assertNotIn('sim_motor_bridge', listed.stdout)
            pid = int(pid_file.read_text().strip()) if pid_file.exists() else 0
            if pid:
                try:
                    os.kill(pid, 0)
                except OSError:
                    pid = 0
                else:
                    os.kill(pid, signal.SIGKILL)
                    self.fail('session leader survived stop')


if __name__ == '__main__':
    unittest.main()
