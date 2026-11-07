"""Exercise the actual bounded loader with service/clock doubles; no ROS needed."""

import asyncio
import runpy
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch

from test_full_map_default import fake_ros, NAV

NAMES = ['map_server', 'amcl', 'lifecycle_manager_localization', 'controller_server',
         'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator',
         'waypoint_follower', 'velocity_smoother', 'collision_monitor',
         'lifecycle_manager_navigation']
LEGACY_NAVIGATION = [name for name in NAMES[3:] if name != 'collision_monitor']


class Future:
    def __init__(self, response=None, polls=0, error=None):
        self.response, self.polls, self.error = response, polls, error
        self.finished = polls == 0
        self.cancelled = False

    def done(self):
        if self.polls is not None and not self.finished:
            self.polls -= 1
            self.finished = self.polls <= 0
        return self.finished or self.cancelled

    def result(self):
        if self.error:
            raise self.error
        return self.response

    def cancel(self):
        self.cancelled = True


class Client:
    def __init__(self, factory):
        self.factory = factory
        self.requests, self.futures, self.removed = [], [], []
        self.ready = lambda: True

    def service_is_ready(self):
        return self.ready()

    def call_async(self, request):
        if self.futures:
            assert self.futures[-1].finished, 'overlapping load requests'
        self.requests.append(request)
        future = self.factory(request, len(self.requests))
        self.futures.append(future)
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


class ComponentLoadingTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        with fake_ros():
            self.source = runpy.run_path(str(NAV / 'launch/include/bringup.launch.py'))
            self.cls = self.source['LoadNav2Components']
        self.globals = self.cls.execute.__globals__
        self.requests = [SimpleNamespace(node_name=name, node_namespace='', parameters=['original']) for name in NAMES]
        self.now = 100.0
        self.context = SimpleNamespace(is_shutdown=False, emit_event=AsyncMock(),
                                       asyncio_loop=asyncio.get_event_loop(), futures=[])
        self.context.add_completion_future = self.context.futures.append
        self.load = Client(lambda request, i: Future(SimpleNamespace(success=True,
            full_node_name='/' + request.node_name, unique_id=i, error_message='')))
        self.inventory = Client(lambda request, i: Future(SimpleNamespace(
            full_node_names=['/' + n for n in NAMES], unique_ids=list(range(1, len(NAMES) + 1)))))
        self.node = Mock()
        self.node.create_client.side_effect = lambda kind, name: self.load if name.endswith('/load_node') else self.inventory
        self.loader = self.cls(self.requests, 'nav2_container', '60')
        self.sleep = asyncio.sleep

    async def advance(self, _delay):
        self.now += 0.1
        await self.sleep(0)

    async def run_loader(self, timeout=60):
        with patch.dict(self.globals, monotonic=lambda: self.now,
                        asyncio=SimpleNamespace(sleep=self.advance, CancelledError=asyncio.CancelledError)):
            await self.loader._load(self.context, self.node, self.load, self.inventory, self.requests, timeout)

    def assert_failed(self, stage):
        self.context.emit_event.assert_awaited_once()
        self.assertIn(stage, self.context.emit_event.call_args.args[0].kwargs['reason'])
        self.assertFalse(any('NAV2_COMPONENTS_LOADED' in str(call) for call in self.loader.logger.info.call_args_list))
        self.assertEqual(self.node.destroy_client.call_count, 2)

    async def test_all_full_components_load_in_order_without_overlap_and_inventory_before_success(self):
        original = self.load.factory
        self.load.factory = lambda request, i: self.delayed(original(request, i))
        await self.run_loader()
        self.assertEqual([r.node_name for r in self.load.requests], NAMES)
        self.assertEqual(len(self.inventory.requests), 1)
        self.context.emit_event.assert_not_awaited()
        count = len(NAMES)
        self.assertTrue(any('{0}/{0}'.format(count) in str(c) for c in self.loader.logger.info.call_args_list))
        self.assertEqual(self.node.destroy_client.call_count, 2)

    @staticmethod
    def delayed(future):
        future.polls, future.finished = 3, False
        return future

    async def test_service_readiness_is_required_before_first_load(self):
        def ready():
            if self.now < 100.3:
                self.assertFalse(self.load.requests)
                return False
            return True
        self.load.ready = ready
        await self.run_loader()
        self.assertEqual(len(self.load.requests), len(NAMES))

    async def test_missing_service_times_out_and_stops_without_load_or_retry(self):
        self.load.ready = lambda: False
        with self.assertRaisesRegex(RuntimeError, 'deadline'):
            await self.run_loader(timeout=0.2)
        self.assertEqual(self.load.requests, [])
        self.assert_failed('/map_server')

    async def test_unanswered_load_is_removed_cancelled_and_never_retried(self):
        self.load.factory = lambda request, i: Future(polls=None)
        with self.assertRaisesRegex(RuntimeError, 'deadline'):
            await self.run_loader(timeout=0.2)
        self.assertEqual(len(self.load.requests), 1)
        self.assertTrue(self.load.futures[0].cancelled)
        self.assertEqual(self.load.removed, self.load.futures)
        self.assert_failed('/map_server')

    async def test_localization_rejection_prevents_any_navigation_load(self):
        original = self.load.factory
        def response(request, i):
            future = original(request, i)
            if i == 2:
                future.response.success = False
                future.response.error_message = 'fixture plugin missing'
            return future
        self.load.factory = response
        with self.assertRaisesRegex(RuntimeError, 'fixture plugin missing'):
            await self.run_loader()
        self.assertEqual([r.node_name for r in self.load.requests], NAMES[:2])
        self.assert_failed('/amcl')

    async def test_navigation_failure_aborts_remaining_components(self):
        original = self.load.factory
        def response(request, i):
            future = original(request, i)
            if i == 5:
                future.response.success = False
            return future
        self.load.factory = response
        with self.assertRaisesRegex(RuntimeError, 'load rejected'):
            await self.run_loader()
        self.assertEqual(len(self.load.requests), 5)
        self.assert_failed('/smoother_server')

    async def test_service_exception_is_not_hidden(self):
        self.load.factory = lambda request, i: Future(error=ValueError('fixture service error'))
        with self.assertRaisesRegex(RuntimeError, 'fixture service error'):
            await self.run_loader()
        self.assert_failed('/map_server')

    async def test_no_response_fails_closed(self):
        self.load.factory = lambda request, i: Future()
        with self.assertRaisesRegex(RuntimeError, 'no response'):
            await self.run_loader()
        self.assert_failed('/map_server')

    async def test_wrong_name_or_duplicate_id_cannot_count_as_loaded(self):
        for field, value in (('full_node_name', '/wrong'), ('unique_id', 1)):
            with self.subTest(field=field):
                self.setUp()
                original = self.load.factory
                def response(request, i):
                    future = original(request, i)
                    if i == 2:
                        setattr(future.response, field, value)
                    return future
                self.load.factory = response
                with self.assertRaisesRegex(RuntimeError, 'unexpected component'):
                    await self.run_loader()
                self.assertEqual(len(self.load.requests), 2)
                self.assert_failed('/amcl')

    async def test_missing_extra_duplicate_or_wrong_inventory_is_fatal(self):
        count = len(NAMES)
        variants = [(["/" + n for n in NAMES[:-1]], list(range(1, count))),
                    (["/" + n for n in NAMES] + ['/extra'], list(range(1, count + 2))),
                    (['/map_server'] * count, list(range(1, count + 1))),
                    (["/" + n for n in NAMES], list(range(2, count + 2)))]
        for names, ids in variants:
            with self.subTest(names=names, ids=ids):
                self.setUp()
                self.inventory.factory = lambda request, i: Future(SimpleNamespace(full_node_names=names, unique_ids=ids))
                with self.assertRaisesRegex(RuntimeError, 'inventory'):
                    await self.run_loader()
                self.assert_failed('final component inventory')

    async def test_one_deadline_covers_entire_chain_not_reset_per_component(self):
        original = self.load.factory
        def response(request, i):
            self.now += 0.1
            return original(request, i)
        self.load.factory = response
        with self.assertRaisesRegex(RuntimeError, 'deadline'):
            await self.run_loader(timeout=0.25)
        self.assertEqual(len(self.load.requests), 3)
        self.assert_failed('/lifecycle_manager_localization')

    async def test_inventory_service_must_also_respond_within_deadline(self):
        self.inventory.factory = lambda request, i: Future(polls=None)
        with self.assertRaisesRegex(RuntimeError, 'deadline'):
            await self.run_loader(timeout=0.2)
        self.assertEqual(len(self.load.requests), len(NAMES))
        self.assertTrue(self.inventory.futures[0].cancelled)
        self.assert_failed('final component inventory')

    async def test_operator_shutdown_cancels_pending_request_without_loading_next(self):
        self.load.factory = lambda request, i: Future(polls=None)
        async def shutdown(_delay):
            self.context.is_shutdown = True
        with patch.object(self, 'advance', shutdown):
            await self.run_loader()
        self.assertEqual(len(self.load.requests), 1)
        self.assertTrue(self.load.futures[0].cancelled)
        self.context.emit_event.assert_not_awaited()
        self.assertEqual(self.node.destroy_client.call_count, 2)

    async def test_execute_snapshots_context_before_scope_changes(self):
        self.context.value = 'original'
        def convert(request, context):
            return SimpleNamespace(node_name=request.node_name, node_namespace='', parameters=[context.value])
        with patch.dict(self.globals, get_composable_node_load_request=convert, get_ros_node=lambda ctx: self.node):
            self.loader.execute(self.context)
            self.context.value = 'changed after GroupAction'
            await self.context.futures[0]
        self.assertEqual([r.parameters for r in self.load.requests], [['original']] * len(NAMES))

    async def test_invalid_deadline_never_initializes_ros(self):
        for value in ('0', '-1', 'nan', 'inf', '301', 'bad'):
            with self.subTest(value=value), patch.dict(self.globals, get_ros_node=Mock()) as g:
                self.loader.timeout = value
                with self.assertRaises((RuntimeError, ValueError)):
                    self.loader.execute(self.context)
                g['get_ros_node'].assert_not_called()

    async def test_duplicate_names_fail_before_client_creation(self):
        self.loader.descriptions = self.requests + [self.requests[0]]
        with patch.dict(self.globals, get_composable_node_load_request=lambda r, ctx: r, get_ros_node=Mock()) as g:
            with self.assertRaisesRegex(RuntimeError, 'COMPONENT_NAMES'):
                self.loader.execute(self.context)
            g['get_ros_node'].assert_not_called()


class AssemblyTests(unittest.TestCase):
    def assemble(self, **changes):
        context = dict(rtabmap='false', full_navigation='true', use_teb='false',
            autostart='false', use_sim_time='false', map='/verified/map.yaml',
            params_file='/reviewed/params.yaml', container_name='nav2_container', nav2_load_timeout='60')
        context.update(changes)
        with fake_ros(), patch.dict('os.environ', {'need_compile':'False'}):
            source = runpy.run_path(str(NAV / 'launch/include/bringup.launch.py'))
            return source['_assemble'](context, str(NAV)), context

    def test_exactly_one_container_one_loader_and_unique_full_descriptions(self):
        actions, context = self.assemble()
        self.assertEqual(len(actions), 2)
        self.assertEqual(actions[0].kwargs['executable'], 'component_container_isolated')
        self.assertEqual([n.kwargs['name'] for n in actions[1].descriptions], NAMES)
        self.assertEqual(actions[1].target_container.perform(context), 'nav2_container')
        self.assertEqual(actions[0].kwargs['name'].perform(context), 'nav2_container')

    def test_both_groups_keep_parameters_map_autostart_and_lifecycle_lists(self):
        actions, context = self.assemble()
        nodes = {n.kwargs['name']: n.kwargs for n in actions[1].descriptions}
        self.assertEqual(nodes['map_server']['parameters'][0], '/reviewed/params.yaml')
        self.assertEqual(nodes['map_server']['parameters'][1]['yaml_filename'].perform(context), '/verified/map.yaml')
        for name in ('lifecycle_manager_localization', 'lifecycle_manager_navigation'):
            self.assertEqual(nodes[name]['parameters'][0]['autostart'].perform(context), 'false')
        self.assertEqual(nodes['lifecycle_manager_localization']['parameters'][0]['node_names'], NAMES[:2])
        self.assertEqual(nodes['lifecycle_manager_navigation']['parameters'][0]['node_names'], NAMES[3:-1])

    def test_rtabmap_keeps_legacy_navigation_only_composition(self):
        for value in ('true','1','TRUE',' True '):
            actions, _ = self.assemble(rtabmap=value, full_navigation='false')
            self.assertEqual([n.kwargs['name'] for n in actions[1].descriptions], LEGACY_NAVIGATION)
        for value in ('false','0','FALSE',' False '):
            actions, _ = self.assemble(rtabmap=value)
            self.assertEqual([n.kwargs['name'] for n in actions[1].descriptions], NAMES)

    def test_invalid_rtabmap_flag_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'INVALID_RTABMAP_FLAG'):
            self.assemble(rtabmap='yes')

    def test_no_timer_no_duplicate_loader_no_hardware_or_auto_activation(self):
        text = (NAV / 'launch/include/bringup.launch.py').read_text()
        self.assertNotIn('TimerAction', text)
        self.assertNotIn('IncludeLaunchDescription', text)
        for forbidden in ('odom_publisher', 'ros_robot_controller', 'minimal_motor_bridge',
                          'send_goal', 'cmd_vel', 'ChangeState'):
            self.assertNotIn(forbidden, text)
        self.assertNotIn('LoadComposableNodes(', text)
