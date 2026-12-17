"""Real Humble launch/request APIs, with all DDS/service/process creation doubled.

This exercises launch context scoping and LaunchService exit codes. It does not
load C++ Nav2 components or establish a ROS graph. Run with a Humble interpreter.
"""

import asyncio
from concurrent.futures import Future
import os
from pathlib import Path
import runpy
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('ROS_LOG_DIR', str(Path(tempfile.gettempdir()).resolve() / 'hsmibot-nav2-offline-logs'))
try:
    from composition_interfaces.srv import ListNodes, LoadNode
    from launch import Action, LaunchContext, LaunchDescription, LaunchService
    from launch.actions import GroupAction, SetLaunchConfiguration
    from launch_ros.actions import LoadComposableNodes
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
    HUMBLE = True
except ImportError:
    HUMBLE = False

ROOT = Path(__file__).resolve().parents[2]
NAV = ROOT / 'ros2_ws/src/navigation'
NAMES = ['map_server', 'amcl', 'lifecycle_manager_localization', 'controller_server',
         'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator',
         'waypoint_follower', 'velocity_smoother', 'collision_monitor',
         'lifecycle_manager_navigation']


@unittest.skipUnless(HUMBLE, 'BLOCKED: real ROS 2 Humble launch/message packages unavailable')
class HumbleLaunchTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.source = runpy.run_path(str(NAV / 'launch/include/bringup.launch.py'))
        self.globals = self.source['_assemble'].__globals__
        self.context = LaunchContext()
        self.context.launch_configurations.update(rtabmap='false', full_navigation='true', use_teb='false',
            autostart='false', use_sim_time='false', map='/verified/map_classroom_3_20261023.yaml',
            params_file=str(NAV/'config/nav2_params.yaml'), container_name='nav2_container',
            nav2_load_timeout='60', log_level='info')

    def assemble(self):
        with patch.dict(os.environ, need_compile='True'), \
                patch('ament_index_python.packages.get_package_share_directory', return_value=str(NAV)):
            return self.source['_assemble'](self.context, str(NAV))

    def requests(self):
        return [get_composable_node_load_request(node, self.context) for node in self.assemble()[1].descriptions]

    @staticmethod
    def params(request):
        return {p.name:p.value for p in request.parameters}

    def test_real_humble_converts_all_full_descriptions(self):
        requests = self.requests()
        self.assertEqual([r.node_name for r in requests], NAMES)
        self.assertEqual(len({(r.package_name,r.plugin_name,r.node_name) for r in requests}), len(NAMES))
        self.assertTrue(all(r.node_namespace in ('', '/') for r in requests))
        self.assertEqual([self.source['LoadNav2Components']._name(r) for r in requests], ['/' + n for n in NAMES])
        self.assertTrue(all(r.package_name.startswith('nav2_') for r in requests))

    def test_real_yaml_map_autostart_and_lifecycle_lists_survive_conversion(self):
        requests = {r.node_name:r for r in self.requests()}
        params = self.params(requests['map_server'])
        self.assertEqual(params['yaml_filename'].string_value, '/verified/map_classroom_3_20261023.yaml')
        for name, names in (('lifecycle_manager_localization',NAMES[:2]),
                            ('lifecycle_manager_navigation',NAMES[3:-1])):
            values = self.params(requests[name])
            self.assertFalse(values['autostart'].bool_value)
            self.assertEqual(list(values['node_names'].string_array_value), names)
            self.assertEqual(self.params(requests['controller_server'])['FollowPath.max_speed_xy'].double_value, 0.25)

    def test_real_full_remappings_are_preserved(self):
        requests = {r.node_name:r for r in self.requests()}
        for name in ('controller_server','behavior_server'):
            self.assertIn('cmd_vel:=/full/cmd_vel_nav', requests[name].remap_rules)
        self.assertIn('cmd_vel_smoothed:=/full/cmd_vel_smoothed', requests['velocity_smoother'].remap_rules)
        self.assertEqual(requests['collision_monitor'].package_name, 'nav2_collision_monitor')
        self.assertEqual(requests['collision_monitor'].plugin_name, 'nav2_collision_monitor::CollisionMonitor')
        self.assertIn('navigate_to_pose:=/full/navigate_to_pose', requests['bt_navigator'].remap_rules)
        self.assertIn('speed_limit:=/full/speed_limit', requests['controller_server'].remap_rules)

    def test_standalone_child_launches_still_build_their_existing_loaders(self):
        for filename, count in (('localization.launch.py',3), ('navigation_base.launch.py',9)):
            with patch.dict(os.environ, need_compile='True'), \
                    patch('ament_index_python.packages.get_package_share_directory',return_value=str(NAV)):
                child=runpy.run_path(str(NAV/'launch/include'/filename))
                declarations=child['launch_setup'](self.context)
                self.assertTrue(declarations)
                actions=child['_load_components'](self.context)
                self.assertEqual(len(actions),1)
                self.assertIsInstance(actions[0], LoadComposableNodes)
                self.assertEqual(len(child['composable_nodes'](self.context)),count)

    def clients(self, reject_at=None, ready=True):
        loaded, created = [], []
        def completed(value):
            future=Future()
            future.set_result(value)
            return future
        def call_load(request):
            loaded.append(request)
            index=len(loaded)
            return completed(LoadNode.Response(success=index!=reject_at,
                full_node_name='/' + request.node_name, unique_id=index,
                error_message='fixture component failure' if index==reject_at else ''))
        load=SimpleNamespace(service_is_ready=lambda:ready, call_async=call_load)
        inventory=SimpleNamespace(service_is_ready=lambda:ready, call_async=lambda request:completed(
            ListNodes.Response(full_node_names=['/' + r.node_name for r in loaded],
                               unique_ids=list(range(1,len(loaded)+1)))))
        node=Mock()
        def create(kind,name):
            created.append(name)
            return load if kind is LoadNode else inventory
        node.create_client.side_effect=create
        return node,loaded,created

    async def launch(self, reject_at=None, ready=True, timeout='60'):
        node,loaded,created=self.clients(reject_at,ready)
        containers=[]
        class NoProcessContainer(Action):
            def __init__(self,**kwargs):
                super().__init__()
                self.kwargs=kwargs
            def execute(self,context):
                containers.append(self.kwargs)
        service=LaunchService(argv=[],noninteractive=True)
        initial=[SetLaunchConfiguration(k,v) for k,v in self.context.launch_configurations.items()]
        initial.append(SetLaunchConfiguration('nav2_load_timeout',timeout))
        with patch.dict(os.environ, need_compile='True'), \
                patch('ament_index_python.packages.get_package_share_directory',return_value=str(NAV)), \
                patch.dict(self.globals,Node=NoProcessContainer,get_ros_node=lambda ctx:node,
                           get_package_share_directory=lambda name:str(NAV)), \
                patch('rclpy.init',side_effect=AssertionError('DDS initialization forbidden')), \
                patch('rclpy.create_node',side_effect=AssertionError('ROS node creation forbidden')), \
                patch('subprocess.Popen',side_effect=AssertionError('process execution forbidden')):
            service.include_launch_description(LaunchDescription(initial + self.source['launch_setup'](self.context)))
            code=await asyncio.wait_for(service.run_async(),timeout=3)
        self.assertEqual(len(containers),1)
        self.assertEqual(containers[0]['executable'],'component_container_isolated')
        self.assertEqual(created,['nav2_container/_container/load_node','nav2_container/_container/list_nodes'])
        self.assertEqual(node.destroy_client.call_count,2)
        return code,loaded

    async def test_real_launch_service_success_with_fake_responses_no_ros_or_process(self):
        code,loaded=await self.launch()
        self.assertEqual(code,0)
        self.assertEqual([r.node_name for r in loaded],NAMES)

    async def test_real_launch_service_rejection_exits_nonzero_and_stops_sequence(self):
        code,loaded=await self.launch(reject_at=2)
        self.assertEqual(code,1)
        self.assertEqual([r.node_name for r in loaded],NAMES[:2])

    async def test_real_launch_service_missing_container_is_bounded_and_nonzero(self):
        code,loaded=await self.launch(ready=False,timeout='0.1')
        self.assertEqual(code,1)
        self.assertEqual(loaded,[])

    async def test_real_scoped_context_is_snapshotted_before_group_restoration(self):
        loader=self.assemble()[1]
        node,loaded,_created=self.clients()
        service=LaunchService(argv=[],noninteractive=True)
        scope=[SetLaunchConfiguration(k,v) for k,v in self.context.launch_configurations.items()]
        scope.append(loader)
        with patch.dict(self.globals,get_ros_node=lambda ctx:node), \
                patch('rclpy.init',side_effect=AssertionError('DDS forbidden')), \
                patch('subprocess.Popen',side_effect=AssertionError('process forbidden')):
            service.include_launch_description(LaunchDescription([
                GroupAction(scope),SetLaunchConfiguration('autostart','true')]))
            self.assertEqual(await asyncio.wait_for(service.run_async(),timeout=3),0)
        for request in loaded:
            if request.node_name.startswith('lifecycle_manager'):
                self.assertFalse(self.params(request)['autostart'].bool_value)
