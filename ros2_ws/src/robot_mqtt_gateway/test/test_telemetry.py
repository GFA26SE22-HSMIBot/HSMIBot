"""Telemetry offline tests: fake MQTT client and clock; no ROS, sockets or devices."""

import contextlib
from dataclasses import asdict, replace
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from helpers import ROOT
from robot_mqtt_gateway.host_metrics import FakeHostMetrics, HostMetrics
from robot_mqtt_gateway.protocol import SCHEMA, Rejected, canonical
from robot_mqtt_gateway.telemetry import (
    ENVIRONMENT_FRESH_SECONDS, MESSAGE_EXPIRY_SECONDS, PLAN_FRESH_SECONDS, PLAN_MAX_POINTS, PLAN_MIN_SPACING_M, TelemetryConfig,
    TelemetryLoop, TelemetryPublisher, TelemetryState, main, simplify,
)

HOST_SAMPLE = dict(ageMs=0, hostname='hsmibot', model='Raspberry Pi 5 Model B Rev 1.0',
                   serial='d83add36a1b2c3d4', cpuCount=4, cpuPercent=18.4, cpuTempC=47.2,
                   memoryPercent=41.5, uptimeSeconds=86421)

EXAMPLE = ROOT / 'ops/mqtt/telemetry.json.example'


class ConfigTests(unittest.TestCase):
    def test_example_is_disabled_and_check_is_offline(self):
        self.assertFalse(TelemetryConfig.load(EXAMPLE).enabled)
        with patch('robot_mqtt_gateway.telemetry.run', side_effect=AssertionError('live forbidden')), \
                patch('socket.create_connection', side_effect=AssertionError('network forbidden')), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(['--config', str(EXAMPLE), '--check-config']), 0)
            self.assertNotIn('rclpy', sys.modules)

    def test_disabled_config_refuses_to_run(self):
        with patch('robot_mqtt_gateway.telemetry.run', side_effect=AssertionError('live forbidden')), \
                contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main(['--config', str(EXAMPLE), '--run']), 2)

    def test_command_capable_principals_rejected(self):
        base = asdict(TelemetryConfig.load(EXAMPLE))
        for changes in (dict(username='hsmibot-robot'), dict(client_id='hsmibot-robot'),
                        dict(username='hsmibot-backend-active')):
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                TelemetryConfig(**dict(base, **changes))

    def test_bounds_and_topics_validated(self):
        base = asdict(TelemetryConfig.load(EXAMPLE))
        for changes in (dict(broker_port=1883), dict(period_seconds=0.1), dict(period_seconds=True),
                        dict(pose_topic='amcl_pose'), dict(battery_topic='/bad topic'), dict(plan_topic='plan'),
                        dict(environment_topic='environment'),
                        dict(ca_file='relative.pem'), dict(topic_prefix='/bad'), dict(enabled='yes'),
                        dict(base_frame='/base_footprint'), dict(base_frame='map'), dict(base_frame='')):
            with self.subTest(changes=changes), self.assertRaises(Rejected):
                TelemetryConfig(**dict(base, **changes))
        with self.assertRaises(Rejected):
            TelemetryConfig.load(Path('/nonexistent/telemetry.json'))
        with tempfile.TemporaryDirectory(prefix='mqtt-telemetry-') as directory:
            path = Path(directory) / 'extra.json'
            path.write_text(json.dumps(dict(base, unknown=1)))
            with self.assertRaises(Rejected):
                TelemetryConfig.load(path)


class StateTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.state = TelemetryState(monotonic=lambda: self.now, host_metrics=FakeHostMetrics(HOST_SAMPLE))

    def snapshot(self):
        return self.state.snapshot('b' * 32, 7, 1800000000.25)

    def test_empty_state_reports_nulls_not_guesses(self):
        value = self.snapshot()
        self.assertEqual(value['type'], 'TELEMETRY')
        self.assertEqual(value['robotId'], 'hsmibot')
        self.assertEqual(value['sentAt'], '2027-01-15T08:00:00.250Z')
        self.assertIsNone(value['pose'])
        self.assertIsNone(value['batteryMillivolts'])
        self.assertIsNone(value['navigation'])
        self.assertEqual(value['host'], HOST_SAMPLE)

    def test_planar_quaternion_yaw_and_rounding(self):
        yaw = 1.2
        self.state.on_pose('map', 1.23456, -2.0, math.sin(yaw / 2), math.cos(yaw / 2))
        self.now += 0.25
        pose = self.snapshot()['pose']
        self.assertEqual((pose['x'], pose['y'], pose['frameId']), (1.235, -2.0, 'map'))
        self.assertAlmostEqual(pose['yaw'], 1.2, places=4)
        self.assertEqual(pose['ageMs'], 250)

    def test_non_map_frame_nonfinite_and_out_of_range_pose_ignored(self):
        for args in (('odom', 1, 1, 0, 1), ('map', math.nan, 0, 0, 1), ('map', 0, math.inf, 0, 1),
                     ('map', 2000, 0, 0, 1)):
            with self.subTest(args=args):
                self.state.on_pose(*args)
                self.assertIsNone(self.snapshot()['pose'])

    def test_stale_values_become_null(self):
        self.state.on_pose('map', 1, 2, 0, 1)
        self.state.on_battery(7900)
        self.state.on_navigation_status(json.dumps(dict(deadline=1, execution=None, faulted=False, graph_ready=True)))
        value = self.snapshot()
        self.assertEqual(value['batteryMillivolts'], 7900)
        self.assertEqual(value['navigation'], dict(armed=False, faulted=False, graphReady=True))
        self.now += 5.01
        value = self.snapshot()
        self.assertIsNone(value['pose'])
        self.assertIsNone(value['navigation'])
        self.assertEqual(value['batteryMillivolts'], 7900)
        self.now += 25
        self.assertIsNone(self.snapshot()['batteryMillivolts'])

    def test_stationary_robot_keeps_reporting_pose_from_fresh_tf(self):
        # AMCL published once, then stopped; TF map->base_footprint keeps arriving each tick.
        self.state.on_pose('map', 1, 2, 0, 1)
        for _ in range(20):
            self.now += 1.0
            self.state.on_pose('map', 1, 2, 0, 1, age_seconds=0.2, source='ODOMETRY')
        pose = self.snapshot()['pose']
        self.assertEqual((pose['x'], pose['y']), (1.0, 2.0))
        self.assertEqual(pose['ageMs'], 200)
        self.assertEqual(pose['source'], 'ODOMETRY')

    def test_stale_tf_never_revives_a_pose(self):
        self.state.on_pose('map', 1, 2, 0, 1, age_seconds=6.0)
        self.assertIsNone(self.snapshot()['pose'])

    def test_older_observation_never_replaces_a_newer_one(self):
        self.state.on_pose('map', 3, 4, 0, 1)
        self.state.on_pose('map', 9, 9, 0, 1, age_seconds=1.5)
        self.assertEqual(self.snapshot()['pose']['x'], 3.0)

    def test_future_dated_tf_reports_zero_age(self):
        self.state.on_pose('map', 1, 2, 0, 1, age_seconds=-0.8)
        self.assertEqual(self.snapshot()['pose']['ageMs'], 0)
        self.state.on_pose('map', 5, 5, 0, 1, age_seconds=math.nan)
        self.assertEqual(self.snapshot()['pose']['x'], 1.0)

    def test_invalid_battery_and_status_ignored(self):
        for value in (0, -1, 70000, True, 7.9):
            self.state.on_battery(value)
        for raw in ('{', '[]', json.dumps(dict(faulted='no', graph_ready=True))):
            self.state.on_navigation_status(raw)
        value = self.snapshot()
        self.assertIsNone(value['batteryMillivolts'])
        self.assertIsNone(value['navigation'])

    def test_armed_execution_reported(self):
        self.state.on_navigation_status(json.dumps(dict(deadline=1, execution='s:step', faulted=False, graph_ready=True)))
        self.assertTrue(self.snapshot()['navigation']['armed'])

    def test_motor_diagnostics_do_not_add_mqtt_navigation_fields(self):
        self.state.on_navigation_status(json.dumps(dict(
            deadline=1, execution=None, faulted=True, graph_ready=False,
            fault_reason='SCAN_STAMP_STALE age=0.410s limit=0.430s',
            readiness_reason='SCAN_STAMP_STALE age=0.410s limit=0.430s')))
        self.assertEqual(self.snapshot()['navigation'],
                         dict(armed=False, faulted=True, graphReady=False))

    def test_payload_within_wire_limit(self):
        self.state.on_pose('map', -999.999, 999.999, -0.7, 0.7)
        self.state.on_battery(65535)
        self.state.on_navigation_status(json.dumps(dict(execution='s:step', faulted=False, graph_ready=True)))
        self.state.on_plan('map', [(-999.99 + i, 999.99 - i) for i in range(500)])
        self.assertEqual(len(self.snapshot()['plan']['points']), PLAN_MAX_POINTS)
        self.assertLess(len(canonical(self.snapshot())), 4096)

    def test_no_plan_omits_the_key(self):
        self.assertNotIn('plan', self.snapshot())

    def test_no_environment_source_omits_the_key(self):
        self.assertNotIn('environment', self.snapshot())

    def test_configured_environment_source_without_sample_is_null(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment'])

    def test_environment_object_is_complete_aged_and_allows_dht_null(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        state.on_environment(json.dumps(dict(available=True, mq2RawAdc=None, mq135RawAdc=198,
                                             temperatureC=None, humidityPct=61.04, uptimeMs=2000)))
        self.now += 0.42
        environment = state.snapshot('b' * 32, 7, 1800000000.25)['environment']
        self.assertEqual(environment, dict(ageMs=420, mq2RawAdc=None, mq135RawAdc=198,
                                           temperatureC=None, humidityPct=61.0))
        self.assertEqual(set(environment), {'ageMs', 'mq2RawAdc', 'mq135RawAdc', 'temperatureC', 'humidityPct'})

    def test_filtered_mega_adc_is_forwarded_unchanged(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        raw = dict(available=True, mq2RawAdc=295, mq135RawAdc=315, temperatureC=None,
                   humidityPct=None, uptimeMs=2000, mq2Adc=300, mq135Adc=320)
        state.on_environment(json.dumps(raw))
        payload = state.snapshot('b' * 32, 7, 1800000000.25)['environment']
        self.assertEqual((payload['mq2Adc'], payload['mq135Adc']), (300, 320))
        self.assertNotIn('mq2', payload)
        state.on_environment(json.dumps(dict(raw, mq2Adc=None)))
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment']['mq2Adc'])
        state.on_environment(json.dumps(dict(raw, mq2Adc=1024)))
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment'])

    def test_a3_battery_overrides_board_and_expires_on_disconnect(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        state.on_battery(7010)
        state.on_environment(json.dumps(dict(available=True, mq2RawAdc=1, mq135RawAdc=2,
                                             temperatureC=27.4, humidityPct=61.0,
                                             uptimeMs=2000, batteryMillivolts=14800)))
        self.assertEqual(state.snapshot('b' * 32, 7, 1800000000.25)['batteryMillivolts'], 14800)
        self.assertNotIn('batteryMillivolts', state.snapshot('b' * 32, 7, 1800000000.25)['environment'])
        self.now += ENVIRONMENT_FRESH_SECONDS + 0.01
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['batteryMillivolts'])
        state.on_environment(json.dumps(dict(available=False)))
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['batteryMillivolts'])

    def test_a3_battery_ema_resets_after_outage_or_stale_gap(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)

        def sample(millivolts):
            state.on_environment(json.dumps(dict(available=True, mq2RawAdc=1, mq135RawAdc=2,
                                                 temperatureC=27.4, humidityPct=61.0,
                                                 uptimeMs=2000, batteryMillivolts=millivolts)))

        def battery():
            return state.snapshot('b' * 32, 7, 1800000000.25)['batteryMillivolts']

        sample(10000)
        self.assertEqual(battery(), 10000)
        self.now += 0.5
        sample(9000)
        self.assertEqual(battery(), 10000)
        state.on_environment(json.dumps(dict(available=False)))
        self.assertIsNone(battery())
        sample(9000)
        self.assertEqual(battery(), 9000)
        self.now += ENVIRONMENT_FRESH_SECONDS + 0.01
        self.assertIsNone(battery())
        sample(8000)
        self.assertEqual(battery(), 8000)

    def test_a3_battery_publish_quantizes_and_filters_small_variation(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)

        def sample(millivolts):
            state.on_environment(json.dumps(dict(available=True, mq2RawAdc=1, mq135RawAdc=2,
                                                 temperatureC=27.4, humidityPct=61.0,
                                                 uptimeMs=2000, batteryMillivolts=millivolts)))

        def battery():
            return state.snapshot('b' * 32, 7, 1800000000.25)['batteryMillivolts']

        sample(16731)
        self.assertEqual(battery(), 16700)
        self.now += 0.5
        sample(16734)
        self.assertEqual(battery(), 16700)
        self.now += 0.5
        sample(16800)
        self.assertEqual(battery(), 16700)

        # The EMA must move past the rounding threshold after a sustained increase.
        for _ in range(20):
            self.now += 0.5
            sample(16800)
        self.assertEqual(battery(), 16800)

    def test_environment_unavailable_invalid_and_stale_are_null(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        valid = json.dumps(dict(available=True, mq2RawAdc=1, mq135RawAdc=2,
                                temperatureC=27.4, humidityPct=61, uptimeMs=2))
        state.on_environment(valid)
        state.on_environment(json.dumps(dict(available=False)))
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment'])
        state.on_environment(valid)
        state.on_environment('{')
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment'])
        state.on_environment(valid)
        self.now += ENVIRONMENT_FRESH_SECONDS + 0.01
        self.assertIsNone(state.snapshot('b' * 32, 7, 1800000000.25)['environment'])

    def test_environment_matches_backend_compatible_schema(self):
        branch = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')
        self.assertNotIn('environment', branch['required'])
        schema = branch['properties']['environment']['oneOf'][1]
        self.assertEqual(set(schema['required']), {'ageMs', 'mq2RawAdc', 'mq135RawAdc', 'temperatureC', 'humidityPct'})
        self.assertFalse(schema['additionalProperties'])
        self.assertIn('mq2', schema['properties'])
        self.assertIn('mq135', schema['properties'])

    def test_environment_forwards_optional_gas_estimates(self):
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        state.on_environment(json.dumps(dict(
            available=True, mq2RawAdc=213, mq135RawAdc=198, temperatureC=27.4, humidityPct=61.0, uptimeMs=9,
            mq2=dict(gas='SMOKE', calibrationStatus='READY', ppm=420.5, rsOhm=12000.0),
            mq135=dict(gas='CO2_EQ', calibrationStatus='UNCALIBRATED', ppm=None))))
        environment = state.snapshot('b' * 32, 7, 1800000000.25)['environment']
        self.assertEqual(environment['mq2']['ppm'], 420.5)
        self.assertEqual(environment['mq135']['calibrationStatus'], 'UNCALIBRATED')
        self.assertIsNone(environment['mq135']['ppm'])

    def test_environment_forwards_extrapolated_ppm_without_dropping_sample(self):
        """CALIBRATED+BELOW_RANGE+ppm must not null the whole environment block."""
        state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
        state.on_environment(json.dumps(dict(
            available=True, mq2RawAdc=280, mq135RawAdc=199, temperatureC=25.0, humidityPct=52.0, uptimeMs=9,
            mq2=dict(gas='SMOKE', calibrationStatus='CALIBRATED', measurementStatus='BELOW_RANGE',
                     ppm=18.2, rsOhm=13267.9, rsOverR0=9.75),
            mq135=dict(gas='CO2_EQ', calibrationStatus='READY', measurementStatus='READY', ppm=112.5))))
        environment = state.snapshot('b' * 32, 7, 1800000000.25)['environment']
        self.assertIsNotNone(environment)
        self.assertEqual(environment['mq2RawAdc'], 280)
        self.assertEqual(environment['mq2']['ppm'], 18.2)
        self.assertEqual(environment['mq2']['measurementStatus'], 'BELOW_RANGE')
        self.assertEqual(environment['mq135']['ppm'], 112.5)

    def test_environment_keeps_adc_when_verified_model_is_outside_its_range(self):
        for measurement in ('BELOW_RANGE', 'OUT_OF_RANGE'):
            state = TelemetryState(monotonic=lambda: self.now, environment_source=True)
            state.on_environment(json.dumps(dict(
                available=True, mq2RawAdc=250, mq135RawAdc=320, temperatureC=27.0,
                humidityPct=None, uptimeMs=7000,
                mq2=dict(gas='LPG', calibrationStatus='CALIBRATED', measurementStatus='READY',
                         ppm=450.5),
                mq135=dict(gas='CO2_EQ', calibrationStatus='CALIBRATED',
                           measurementStatus=measurement, ppm=None),
            )))
            sample = state.snapshot('b' * 32, 7, 1800000000.25)['environment']
            self.assertEqual(sample['mq2RawAdc'], 250)
            self.assertEqual(sample['mq135RawAdc'], 320)
            self.assertEqual(sample['mq2']['ppm'], 450.5)
            self.assertEqual(sample['mq2']['calibrationStatus'], 'CALIBRATED')
            self.assertEqual(sample['mq135']['measurementStatus'], measurement)
            self.assertIsNone(sample['mq135']['ppm'])

    def test_plan_is_reduced_keeps_both_ends_and_reports_age(self):
        points = [(i * 0.01, 0.5 + i * 0.002) for i in range(401)]  # 4 m at 1 cm spacing
        self.state.on_plan('map', points)
        self.now += 0.4
        plan = self.snapshot()['plan']
        self.assertEqual((plan['frameId'], plan['ageMs']), ('map', 400))
        self.assertEqual(len(plan['points']), PLAN_MAX_POINTS)
        self.assertEqual(plan['points'][0], [0.0, 0.5])
        self.assertEqual(plan['points'][-1], [4.0, 1.3])
        steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(plan['points'], plan['points'][1:])]
        self.assertGreaterEqual(min(steps), PLAN_MIN_SPACING_M)

    def test_short_paths_are_deduplicated_not_padded(self):
        self.assertEqual(simplify([(0, 0), (0.01, 0), (0.02, 0), (1.0, 0)]), [[0, 0], [1.0, 0]])
        self.state.on_plan('map', [(1, 1), (1.001, 1.001)])
        self.assertEqual(self.snapshot()['plan']['points'], [[1.0, 1.0], [1.0, 1.0]])

    def test_stale_plan_disappears(self):
        self.state.on_plan('map', [(0, 0), (1, 1)])
        self.now += PLAN_FRESH_SECONDS + 0.01
        self.assertNotIn('plan', self.snapshot())

    def test_invalid_plan_clears_the_previous_one(self):
        for frame, points in (('odom', [(0, 0), (1, 1)]), ('map', [(0, 0)]), ('map', []),
                              ('map', [(0, 0), (math.nan, 1)]), ('map', [(0, 0), (2000, 0)])):
            with self.subTest(frame=frame, points=points):
                self.state.on_plan('map', [(0, 0), (1, 1)])
                self.state.on_plan(frame, points)
                self.assertNotIn('plan', self.snapshot())

    def test_teleop_ceilings_are_reported_so_the_web_app_never_guesses(self):
        """FE sliders must offer what the Gateway admits, so the ceiling travels with telemetry."""
        with patch.dict('os.environ', {}, clear=True):
            value = self.snapshot()
        self.assertEqual(value['teleop'], dict(maxLinearSpeed=0.2, maxAngularSpeed=0.8))

    def test_reported_ceiling_follows_the_opt_in_profile_and_never_the_mechanical_one(self):
        for raw, expected in (('0.30', 0.3), ('0.05', 0.05), ('0.50', 0.5)):
            with patch.dict('os.environ', {'HSMIBOT_MAX_LINEAR_SPEED': raw}, clear=True):
                self.assertEqual(self.snapshot()['teleop']['maxLinearSpeed'], expected)
        # Angular is fixed, so a turn never depends on which linear profile is in force.
        with patch.dict('os.environ', {'HSMIBOT_MAX_LINEAR_SPEED': '0.30'}, clear=True):
            self.assertEqual(self.snapshot()['teleop']['maxAngularSpeed'], 0.8)

    def test_an_unusable_ceiling_reports_zero_rather_than_a_speed_nobody_configured(self):
        for raw in ('0.6', '0.04', 'fast', 'nan', ''):
            with patch.dict('os.environ', {'HSMIBOT_MAX_LINEAR_SPEED': raw}, clear=True):
                self.assertEqual(self.snapshot()['teleop']['maxLinearSpeed'], 0.0,
                                 'unusable %r must refuse Teleop, not fall back to a default' % raw)

    def test_the_reported_ceiling_is_the_one_the_gateway_enforces(self):
        """One rule: telemetry cannot advertise a speed the Gateway would reject."""
        from robot_mqtt_gateway import full_protocol
        for raw in ('0.30', '0.20', '0.6', 'fast'):
            with patch.dict('os.environ', {'HSMIBOT_MAX_LINEAR_SPEED': raw}, clear=True):
                self.assertEqual(self.snapshot()['teleop']['maxLinearSpeed'],
                                 round(full_protocol.max_linear_speed(), 3))

    def test_plan_matches_the_optional_schema_property(self):
        branch = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')
        self.assertNotIn('plan', branch['required'])
        schema = branch['properties']['plan']
        self.assertEqual(schema['properties']['points']['maxItems'], PLAN_MAX_POINTS)
        self.state.on_plan('/map', [(0, 0), (0.5, 0.5), (1, 1)])
        plan = self.snapshot()['plan']
        self.assertEqual(set(plan), set(schema['required']))
        self.assertTrue(all(len(point) == 2 and all(abs(v) <= 1000 for v in point) for point in plan['points']))

    def test_host_matches_the_optional_schema_property(self):
        branch = next(b for b in SCHEMA['oneOf'] if b['properties']['type'].get('const') == 'TELEMETRY')
        self.assertNotIn('host', branch['required'])
        schema = branch['properties']['host']
        self.assertEqual(set(schema['required']), set(HOST_SAMPLE))
        self.assertFalse(schema['additionalProperties'])
        self.assertEqual(self.snapshot()['host'], HOST_SAMPLE)
        omitted = TelemetryState(monotonic=lambda: self.now, host_metrics=False)
        self.assertNotIn('host', omitted.snapshot('b' * 32, 7, 1800000000.25))

    def test_host_metrics_read_pi_files_and_leave_missing_fields_null(self):
        with tempfile.TemporaryDirectory(prefix='host-metrics-') as directory:
            root = Path(directory)
            (root / 'proc').mkdir()
            (root / 'sys/class/thermal/thermal_zone0').mkdir(parents=True)
            (root / 'proc/cpuinfo').write_text('Model\t\t: Raspberry Pi 5 Model B Rev 1.0\nSerial\t\t: D83ADD36A1B2C3D4\n')
            (root / 'proc/meminfo').write_text('MemTotal:       8000000 kB\nMemAvailable:   4000000 kB\n')
            (root / 'proc/uptime').write_text('1234.56 0.0\n')
            (root / 'proc/stat').write_text('cpu  10 0 10 80 0 0 0\n')
            (root / 'sys/class/thermal/thermal_zone0/temp').write_text('47200\n')
            (root / 'run/host').mkdir(parents=True)
            (root / 'run/host/hostname').write_text('hsmibot\n')
            metrics = HostMetrics(root=root)
            first = metrics.sample()
            self.assertEqual(first['hostname'], 'hsmibot')
            self.assertEqual(first['model'], 'Raspberry Pi 5 Model B Rev 1.0')
            self.assertEqual(first['serial'], 'd83add36a1b2c3d4')
            self.assertEqual(first['cpuTempC'], 47.2)
            self.assertEqual(first['memoryPercent'], 50.0)
            self.assertEqual(first['uptimeSeconds'], 1234)
            self.assertIsNone(first['cpuPercent'])
            (root / 'proc/stat').write_text('cpu  20 0 20 90 0 0 0\n')
            second = metrics.sample()
            self.assertEqual(second['cpuPercent'], 66.7)
        empty = HostMetrics(root='/no/such/host', hostname='bad host').sample()
        self.assertIsNone(empty['hostname'])
        self.assertIsNone(empty['model'])
        self.assertIsNone(empty['serial'])
        self.assertIsNone(empty['cpuTempC'])
        with tempfile.TemporaryDirectory(prefix='host-sysfs-') as directory:
            root = Path(directory)
            (root / 'sys/firmware/devicetree/base').mkdir(parents=True)
            (root / 'sys/firmware/devicetree/base/model').write_text('Raspberry Pi 5 Model B Rev 1.0\n')
            (root / 'sys/firmware/devicetree/base/serial-number').write_text('d83add36a1b2c3d4\n')
            sample = HostMetrics(root=root, hostname='hsmibot').sample()
            self.assertEqual(sample['model'], 'Raspberry Pi 5 Model B Rev 1.0')
            self.assertEqual(sample['serial'], 'd83add36a1b2c3d4')



class FakeMqtt:
    MQTTv5 = 5
    MQTT_ERR_SUCCESS = 0
    CallbackAPIVersion = SimpleNamespace(VERSION2=2)

    def __init__(self):
        self.client = Mock()
        self.client.publish.return_value = SimpleNamespace(rc=0)

    def Client(self, **kwargs):
        self.kwargs = kwargs
        return self.client


class PublisherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='mqtt-telemetry-')
        self.addCleanup(self.temp.cleanup)
        directory = Path(self.temp.name)
        password = directory / 'password'
        password.write_text('telemetry-secret\n')
        password.chmod(0o600)
        self.config = replace(TelemetryConfig.load(EXAMPLE), enabled=True, password_file=str(password),
                              ca_file=str(directory / 'ca.pem'))
        self.mqtt = FakeMqtt()
        with patch('robot_mqtt_gateway.telemetry.ssl.create_default_context') as context:
            self.publisher = TelemetryPublisher(self.config, mqtt=self.mqtt)
        self.context = context.return_value

    def test_tls_verification_and_separate_principal(self):
        self.assertTrue(self.context.check_hostname)
        self.assertEqual(self.mqtt.kwargs['client_id'], 'hsmibot-robot-telemetry')
        self.mqtt.client.username_pw_set.assert_called_once_with('hsmibot-robot-telemetry', 'telemetry-secret')
        self.mqtt.client.subscribe.assert_not_called()

    def test_clean_session_without_persistence(self):
        self.publisher.start()
        kwargs = self.mqtt.client.connect_async.call_args.kwargs
        self.assertTrue(kwargs['clean_start'])
        self.assertEqual(kwargs['properties'].SessionExpiryInterval, 0)
        self.assertEqual(kwargs['port'], 8883)

    def test_publishes_qos0_nonretained_with_short_expiry_only_when_connected(self):
        value = TelemetryState().snapshot('b' * 32, 1, 1800000000.0)
        self.assertFalse(self.publisher.publish(value))
        self.mqtt.client.publish.assert_not_called()
        self.publisher.on_connect(None, None, None, SimpleNamespace(is_failure=False), None)
        self.assertTrue(self.publisher.publish(value))
        args, kwargs = self.mqtt.client.publish.call_args
        self.assertEqual(args[0], 'hsmibot/v2/robots/hsmibot/telemetry')
        self.assertEqual(json.loads(args[1]), value)
        self.assertEqual((kwargs['qos'], kwargs['retain']), (0, False))
        self.assertEqual(kwargs['properties'].MessageExpiryInterval, MESSAGE_EXPIRY_SECONDS)
        self.publisher.on_disconnect(None, None, None, None, None)
        self.assertFalse(self.publisher.publish(value))

    def test_loop_counts_drops_and_increments_sequence(self):
        loop = TelemetryLoop(TelemetryState(), self.publisher, clock=lambda: 1800000000.0)
        loop.tick()
        self.publisher.on_connect(None, None, None, SimpleNamespace(is_failure=False), None)
        loop.tick()
        self.assertEqual((loop.published, loop.dropped, loop.sequence), (1, 1, 2))
        sent = json.loads(self.mqtt.client.publish.call_args.args[1])
        self.assertEqual((sent['sequence'], sent['bootId']), (2, loop.boot_id))

    def test_telemetry_tick_is_independent_of_a_waiting_workflow(self):
        waiting, release = threading.Event(), threading.Event()
        worker = threading.Thread(target=lambda: (waiting.set(), release.wait(1.0)))
        worker.start()
        self.assertTrue(waiting.wait(0.2))
        self.publisher.on_connect(None, None, None, SimpleNamespace(is_failure=False), None)
        state = TelemetryState(environment_source=True)
        state.on_environment(json.dumps(dict(available=True, mq2RawAdc=3, mq135RawAdc=4,
                                             temperatureC=25, humidityPct=50, uptimeMs=1)))
        loop = TelemetryLoop(state, self.publisher, clock=lambda: 1800000000.0)
        loop.tick()
        release.set()
        worker.join(1.0)
        sent = json.loads(self.mqtt.client.publish.call_args.args[1])
        self.assertEqual(sent['environment']['mq2RawAdc'], 3)
        self.assertFalse(worker.is_alive())


if __name__ == '__main__':
    unittest.main()
