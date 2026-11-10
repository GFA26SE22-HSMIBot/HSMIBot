"""One Nav2 container and one bounded, response-ordered component loader."""

import asyncio
import importlib.util
import math
import os
from pathlib import Path
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from composition_interfaces.srv import ListNodes, LoadNode
from launch import Action, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, SetEnvironmentVariable
from launch.events import Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.ros_adapters import get_ros_node


class LoadNav2Components(Action):
    """Resolve requests in scope, then allow exactly one outstanding service call.

    Humble's separate LoadComposableNodes actions each run their own async chain;
    include order and OnExecutionComplete do not wait for service responses.
    Reuse Humble's request conversion, with one overall monotonic deadline and
    fail-closed shutdown on rejection, timeout or an incomplete final inventory.
    """

    def __init__(self, descriptions, target_container, timeout):
        super().__init__()
        self.descriptions = list(descriptions)
        self.target_container = target_container
        self.timeout = timeout
        self.logger = get_logger('hsmibot.nav2_components')

    @staticmethod
    def _name(request):
        return (request.node_namespace or '').rstrip('/') + '/' + request.node_name

    def execute(self, context):
        # Snapshot substitutions before GroupAction restores its launch context.
        target = perform_substitutions(context, normalize_to_list_of_substitutions(self.target_container))
        timeout = float(perform_substitutions(context, normalize_to_list_of_substitutions(self.timeout)))
        if not math.isfinite(timeout) or not 0 < timeout <= 300:
            raise RuntimeError('NAV2_LOAD_INVALID_TIMEOUT: require 0 < seconds <= 300')
        requests = [get_composable_node_load_request(node, context) for node in self.descriptions]
        names = [self._name(request) for request in requests]
        if not names or len(set(names)) != len(names):
            raise RuntimeError('NAV2_LOAD_INVALID_COMPONENT_NAMES')
        node = get_ros_node(context)
        load = node.create_client(LoadNode, target + '/_container/load_node')
        inventory = node.create_client(ListNodes, target + '/_container/list_nodes')
        context.add_completion_future(context.asyncio_loop.create_task(
            self._load(context, node, load, inventory, requests, timeout)))

    async def _wait(self, predicate, context, deadline):
        while True:
            if context.is_shutdown:
                raise asyncio.CancelledError()
            if monotonic() >= deadline:
                raise TimeoutError('overall component loading deadline exceeded')
            if predicate():
                return
            await asyncio.sleep(0.05)

    async def _call(self, client, request, context, deadline):
        await self._wait(client.service_is_ready, context, deadline)
        future = client.call_async(request)
        try:
            await self._wait(future.done, context, deadline)
            return future.result()  # propagate service exceptions; never retry uncertain loads
        finally:
            if not future.done():
                client.remove_pending_request(future)
                future.cancel()

    async def _load(self, context, node, load, inventory, requests, timeout):
        deadline = monotonic() + timeout
        stage = 'container load service readiness'
        try:
            ids = set()
            for index, request in enumerate(requests, 1):
                stage = self._name(request)
                self.logger.info('Loading Nav2 component {}/{} {}'.format(index, len(requests), stage))
                response = await self._call(load, request, context, deadline)
                if response is None or not response.success:
                    raise RuntimeError('load rejected: ' + str(getattr(response, 'error_message', 'no response')))
                if response.full_node_name != stage or response.unique_id in ids:
                    raise RuntimeError('unexpected component name or duplicate component ID')
                ids.add(response.unique_id)
            stage = 'final component inventory'
            response = await self._call(inventory, ListNodes.Request(), context, deadline)
            expected = {self._name(request) for request in requests}
            if (response is None or len(response.full_node_names) != len(requests) or
                    set(response.full_node_names) != expected or set(response.unique_ids) != ids):
                raise RuntimeError('incomplete, duplicate or unexpected component inventory')
            self.logger.info('NAV2_COMPONENTS_LOADED {0}/{0}; lifecycle configuration unchanged; '
                             'navigation execution is not authorized'.format(len(requests)))
        except asyncio.CancelledError:
            return  # operator shutdown must not load another component
        except Exception as exc:
            reason = 'NAV2_COMPONENT_LOAD_FAILED at {}: {}'.format(stage, exc)
            self.logger.error(reason)
            await context.emit_event(Shutdown(reason=reason))
            raise RuntimeError(reason) from exc  # LaunchService reports failure, not a ready graph
        finally:
            for client in (load, inventory):
                try:
                    node.destroy_client(client)
                except Exception:
                    self.logger.warning('Nav2 load client cleanup interrupted during shutdown')


def _components(path, context):
    spec = importlib.util.spec_from_file_location('_hsmibot_' + path.stem.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.composable_nodes(context)


def _assemble(context, package_path):
    rtabmap = LaunchConfiguration('rtabmap').perform(context).strip().lower()
    if rtabmap not in ('true', 'false', '1', '0'):
        raise RuntimeError('INVALID_RTABMAP_FLAG')
    include = Path(package_path) / 'launch/include'
    descriptions = ([] if rtabmap in ('true', '1') else _components(include / 'localization.launch.py', context))
    descriptions += _components(include / 'navigation_base.launch.py', context)
    container = LaunchConfiguration('container_name')
    return [
        Node(name=container, package='rclcpp_components', executable='component_container_isolated',
             parameters=[LaunchConfiguration('params_file'), {'autostart': LaunchConfiguration('autostart')}],
             arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'),
        LoadNav2Components(descriptions, container, LaunchConfiguration('nav2_load_timeout')),
    ]


def launch_setup(context):
    package_path = (get_package_share_directory('navigation')
                    if os.environ.get('need_compile', 'False') == 'True'
                    else os.path.join(os.environ.get('HSMIBOT_ROS_ROOT', '/home/ubuntu/ros2_ws'),
                                      'src/navigation'))
    return [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('rtabmap', default_value='false'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(package_path, 'maps/map_01.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(package_path, 'config/nav2_params.yaml')),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('use_teb', default_value='true'),
        DeclareLaunchArgument('controller_params_file', default_value='',
                              description='Private DWB params copy (opt-in speed profile); empty keeps nav2_controller_dwb.yaml'),
        DeclareLaunchArgument('full_navigation', default_value='false'),
        DeclareLaunchArgument('container_name', default_value='nav2_container'),
        DeclareLaunchArgument('nav2_load_timeout', default_value='60',
                              description='Overall seconds for service discovery, all component loads and inventory; 0 < value <= 300'),
        GroupAction([OpaqueFunction(function=_assemble, args=[package_path])]),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])


if __name__ == '__main__':
    ls = LaunchService()
    ls.include_launch_description(generate_launch_description())
    ls.run()
