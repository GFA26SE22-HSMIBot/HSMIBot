import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchService
from launch import LaunchDescription
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction

ACTION_ENDPOINTS = ('send_goal', 'cancel_goal', 'get_result', 'feedback', 'status')


def action_remaps(name, target):
    return [(name, target)] + [(name + '/_action/' + endpoint, target + '/_action/' + endpoint)
                               for endpoint in ACTION_ENDPOINTS]


def composable_nodes(context):
    # Get the launch directory
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        navigation_package_path = get_package_share_directory('navigation')
    else:
        navigation_package_path = os.path.join(
            os.environ.get('HSMIBOT_ROS_ROOT', '/home/ubuntu/ros2_ws'), 'src/navigation')

    use_teb = LaunchConfiguration('use_teb', default='false').perform(context)
    full_arg = LaunchConfiguration('full_navigation', default='false').perform(context)
    if full_arg not in ('true', 'false'):
        raise RuntimeError('INVALID_FULL_NAVIGATION_FLAG')
    full_navigation = full_arg == 'true'
    velocity_input = '/full/cmd_vel_nav' if full_navigation else 'cmd_vel_nav'
    velocity_output = '/full/cmd_vel_smoothed' if full_navigation else 'cmd_vel'
    # Humble does not apply an action's base-name remap to its hidden _action endpoints.
    # goal_pose would otherwise let any RViz "2D Goal Pose" start a FULL goal.
    full_actions = (action_remaps('navigate_to_pose', '/full/navigate_to_pose') +
                    action_remaps('navigate_through_poses', '/full/disabled_navigate_through_poses') +
                    [('goal_pose', '/full/disabled_goal_pose')]
                    if full_navigation else [])
    full_speed = [('speed_limit', '/full/speed_limit')] if full_navigation else []
    # NavigationGate latches a Mission whose velocity stream stops; Humble's default tree has a 5 s Wait recovery.
    full_tree = ([{'default_nav_to_pose_bt_xml':
                   os.path.join(navigation_package_path, 'config/navigate_to_pose_no_wait.xml')}]
                 if full_navigation else [])
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')

    lifecycle_nodes = ['controller_server',
                       'smoother_server',
                       'planner_server',
                       'behavior_server',
                       'bt_navigator',
                       'waypoint_follower',
                       'velocity_smoother']
    if full_navigation:
        # Activate last: no safe output exists until every upstream Nav2 producer is active.
        lifecycle_nodes.append('collision_monitor')

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    if use_teb == 'true':
        controller_param = os.path.join(navigation_package_path, 'config/nav2_controller_teb.yaml')
    else:
        controller_param = os.path.join(navigation_package_path, 'config/nav2_controller_dwb.yaml')
    # Opt-in private DWB copy written by hsmibot_registered_map.launch.py (speed profile); empty keeps the file above.
    controller_override = LaunchConfiguration('controller_params_file', default='').perform(context)
    if controller_override:
        if use_teb == 'true':
            raise RuntimeError('CONTROLLER_PARAMS_OVERRIDE_REQUIRES_DWB')
        controller_param = controller_override


    nodes = [
        ComposableNode(
            package='nav2_controller',
            plugin='nav2_controller::ControllerServer',
            name='controller_server',
            parameters=[controller_param],
            remappings=remappings + [('cmd_vel', velocity_input)] + full_speed),
        ComposableNode(
            package='nav2_smoother',
            plugin='nav2_smoother::SmootherServer',
            name='smoother_server',
            parameters=[params_file],
            remappings=remappings),
        ComposableNode(
            package='nav2_planner',
            plugin='nav2_planner::PlannerServer',
            name='planner_server',
            parameters=[params_file],
            remappings=remappings),
        ComposableNode(
            package='nav2_behaviors',
            plugin='behavior_server::BehaviorServer',
            name='behavior_server',
            parameters=[params_file],
            remappings=remappings + ([('cmd_vel', velocity_input)] if full_navigation else [])),
        ComposableNode(
            package='nav2_bt_navigator',
            plugin='nav2_bt_navigator::BtNavigator',
            name='bt_navigator',
            parameters=[params_file] + full_tree,
            remappings=remappings + full_actions),
        ComposableNode(
            package='nav2_waypoint_follower',
            plugin='nav2_waypoint_follower::WaypointFollower',
            name='waypoint_follower',
            parameters=[params_file],
            remappings=remappings),
        ComposableNode(
            package='nav2_velocity_smoother',
            plugin='nav2_velocity_smoother::VelocitySmoother',
            name='velocity_smoother',
            parameters=[params_file],
            remappings=remappings +
                       [('cmd_vel', velocity_input), ('cmd_vel_smoothed', velocity_output)]),
    ]
    if full_navigation:
        nodes.append(ComposableNode(
            package='nav2_collision_monitor',
            plugin='nav2_collision_monitor::CollisionMonitor',
            name='collision_monitor',
            parameters=[params_file],
            remappings=remappings))
    nodes.append(ComposableNode(
            package='nav2_lifecycle_manager',
            plugin='nav2_lifecycle_manager::LifecycleManager',
            name='lifecycle_manager_navigation',
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': autostart,
                         'node_names': lifecycle_nodes}]))
    return nodes


def _load_components(context):
    return [LoadComposableNodes(
        target_container=(LaunchConfiguration('namespace'), LaunchConfiguration('container_name')),
        composable_node_descriptions=composable_nodes(context))]


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    package_path = (get_package_share_directory('navigation') if compiled == 'True'
                    else os.path.join(os.environ.get('HSMIBOT_ROS_ROOT', '/home/ubuntu/ros2_ws'),
                                      'src/navigation'))
    return [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(package_path, 'config/nav2_params.yaml')),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('container_name', default_value='nav2_container'),
        DeclareLaunchArgument('use_teb', default_value='false'),
        DeclareLaunchArgument('controller_params_file', default_value=''),
        OpaqueFunction(function=_load_components),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])


if __name__ == '__main__':
    ls = LaunchService()
    ls.include_launch_description(generate_launch_description())
    ls.run()
