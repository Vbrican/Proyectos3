"""Selector G14 de los cinco modos incluidos en el workspace."""
import fcntl
import math
import os
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

MODES = ('camara_usb', 'odometria_sim', 'odometria_real', 'vision_sim', 'vision_real')
CMD = '/robot14/cmd_vel'
DRIVER = ('/robot14', 'jetbot')
_movement_lock = None


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def real_graph(require_driver, require_odom=False):
    """Sondeo sin publicadores y sin daemons, exclusivamente en el dominio del launch."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('prearranque_sprint4', namespace='/robot14')
    recent_odom = None

    def odom_callback(msg):
        nonlocal recent_odom
        pos, ori = msg.pose.pose.position, msg.pose.pose.orientation
        recent_odom = (time.monotonic() if all(map(math.isfinite, (pos.x, pos.y, pos.z,
                        ori.x, ori.y, ori.z, ori.w)))
                        and abs(ori.x**2+ori.y**2+ori.z**2+ori.w**2-1.) < .01 else None)

    try:
        if require_odom:
            node.create_subscription(Odometry, '/robot14/odometry/filtered', odom_callback, 1)
        client = node.create_client(GetParameters, '/robot14/jetbot/get_parameters')
        future = None
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline:
            if require_driver and future is None and client.service_is_ready():
                future = client.call_async(GetParameters.Request(names=['g14_cmd_watchdog_ms']))
            rclpy.spin_once(node, timeout_sec=.1)

        subs = node.get_subscriptions_info_by_topic(CMD)
        global_driver = any((s.node_namespace, s.node_name) == DRIVER
                            for s in node.get_subscriptions_info_by_topic('/cmd_vel'))
        driver_ok = len(subs) == 1 and (subs[0].node_namespace, subs[0].node_name) == DRIVER
        free = node.count_publishers(CMD) == 0
        result = future.result() if future and future.done() else None
        watchdog = bool(result and len(result.values) == 1
                        and result.values[0].type == ParameterType.PARAMETER_INTEGER
                        and result.values[0].integer_value == 300)
        odom_ok = all(node.count_publishers(topic) > 0
                      for topic in ('/robot14/tf', '/robot14/odometry/filtered', '/robot14/scan'))
        node.get_logger().info(f'Driver exclusivo={driver_ok}, cmd_vel libre={free}, '
                               f'watchdog 300 ms={watchdog}, odometría y sensores privados={odom_ok}')
        if not free or global_driver:
            raise RuntimeError('Conflicto en el grafo de movimiento G14.')
        if require_driver and not (driver_ok and watchdog):
            raise RuntimeError('Se requiere /robot14/jetbot exclusivo con watchdog de 300 ms.')
        if require_driver and require_odom and (not odom_ok or recent_odom is None
                                               or time.monotonic()-recent_odom >= .5):
            raise RuntimeError('Se requiere TF, odometría filtrada finita y LiDAR bajo /robot14.')
        if not require_driver and (subs or DRIVER in [(ns, name) for name, ns in node.get_node_names_and_namespaces()]):
            raise RuntimeError('Ya hay hardware G14 en el grafo.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def odometry_real(_context):
    real_graph(require_driver=True, require_odom=True)
    params = str(Path(get_package_share_directory('eurobot_gazebo')) / 'config' / 'nav_jetbot.yaml')
    return [GroupAction([
        PushRosNamespace('robot14'),
        SetRemap(src='/tf', dst='tf'), SetRemap(src='/tf_static', dst='tf_static'),
        SetRemap(src='odom', dst='odometry/filtered'),
        SetRemap(src='/cmd_vel', dst='/robot14/cmd_vel'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom_real',
             arguments=['--x', '1.5', '--y', '1.0', '--yaw', '0',
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        include('eurobot_gazebo', 'navigation.launch.py', namespace='robot14',
                use_sim_time='false', localization='false', rviz='false', params_file=params),
        Node(package='eurobot_gazebo', executable='navegacion_real',
             output='screen', emulate_tty=True, parameters=[{'use_sim_time': False}]),
    ])]


def hardware():
    prefix = Path(get_package_prefix('jetbot_pro_ros2'))
    executable = prefix / 'lib/jetbot_pro_ros2/jetbot'
    if b'g14_cmd_watchdog_ms' not in executable.read_bytes():
        raise RuntimeError('Carga primero la compilación G14 del driver con watchdog de 300 ms.')
    real_graph(require_driver=False)
    return GroupAction([
        PushRosNamespace('robot14'),
        *[SetRemap(src=f'/{topic}', dst=f'/robot14/{topic}') for topic in
          ('cmd_vel', 'tf', 'tf_static', 'scan', 'imu/data', 'wheel/odometry',
           'motor/lset', 'motor/rset', 'motor/lvel', 'motor/rvel')],
        include('jetbot_pro_ros2', 'jetbot.py'),
    ])


def select(context):
    mode = LaunchConfiguration('modo').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    move = LaunchConfiguration('mover').perform(context) == 'true'
    start_hardware = LaunchConfiguration('hardware').perform(context) == 'true'
    real = mode.endswith('_real')
    domains, local = (('28',), '0') if real else (('114', '115'), '1')
    if os.environ.get('ROS_DOMAIN_ID') not in domains or os.environ.get('ROS_LOCALHOST_ONLY') != local:
        raise RuntimeError(f'{mode} requiere dominio {" o ".join(domains)} y ROS_LOCALHOST_ONLY={local}.')

    if real and move:
        global _movement_lock
        runtime = Path(os.getenv('XDG_RUNTIME_DIR') or '/tmp')
        fd = os.open(runtime / f'g14-sprint4-{os.getuid()}.lock',
                     os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(fd)
            raise RuntimeError('Ya hay una demostración real del Sprint 4 activa en este equipo.')
        _movement_lock = fd

    if mode == 'camara_usb':
        return [Node(package='g14_sprint4', executable='camara_cenital', output='screen',
                     parameters=[{'gui': gui == 'true',
                                  'camera_index': int(LaunchConfiguration('camera_index').perform(context))}])]
    if mode == 'odometria_sim':
        return [GroupAction([include('eurobot_gazebo', 'eurobot_world.launch.py', aruco='56', gui=gui)]),
                GroupAction([include('eurobot_gazebo', 'navigation.launch.py', rviz=gui)]),
                TimerAction(period=7., actions=[
                    Node(package='eurobot_gazebo', executable='navegacion_sim', output='screen',
                         parameters=[{'use_sim_time': True}]),
                ])]
    if mode == 'vision_sim':
        return [include('navegacion_vision', 'navegacion_vision.launch.py', sim='true',
                        aruco='56', gui=gui, show_debug=gui)]
    if mode == 'odometria_real':
        if not move:
            real_graph(require_driver=True, require_odom=False)
            return []
        if start_hardware:
            return [hardware(), TimerAction(period=4., actions=[OpaqueFunction(function=odometry_real)])]
        return odometry_real(context)
    if start_hardware:
        raise RuntimeError('Para visión real usa el driver corregido G14 ya iniciado.')
    if move:
        real_graph(require_driver=True)
    return [SetEnvironmentVariable('G14_SPRINT4_ARMADO', '1' if move else '0'),
            Node(package='navegacion_vision_real', executable='vision_navigation',
                 namespace='robot14', output='screen', parameters=[{'mover': move, 'robot_aruco_id': 56}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('modo', default_value='camara_usb', choices=MODES),
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('gui', default_value='true', choices=('true','false')),
        DeclareLaunchArgument('mover', default_value='false', choices=('true','false'),
                              description='Habilitar movimiento de un modo real explícitamente'),
        DeclareLaunchArgument('hardware', default_value='false', choices=('true','false'),
                              description='Iniciar hardware corregido en el JetBot para odometría real'),
        OpaqueFunction(function=select),
    ])
