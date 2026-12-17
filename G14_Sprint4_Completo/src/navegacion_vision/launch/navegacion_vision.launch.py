"""Visión simulada del G14 (ArUco 56), adaptada del G09.

El launch común selecciona este modo con modo:=vision_sim.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'
    if not sim or os.environ.get('ROS_DOMAIN_ID') not in ('114', '115') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Este launch se integra solo como simulación aislada del G14 (dominio 114).')
    aruco_id = int(LaunchConfiguration('aruco').perform(context))
    camera_index = int(LaunchConfiguration('camera_index').perform(context))
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    robot_yaw_offset_deg = float(LaunchConfiguration('robot_yaw_offset_deg').perform(context))
    show_debug = LaunchConfiguration('show_debug').perform(context).lower() == 'true'
    enable_detector = LaunchConfiguration('enable_detector').perform(context).lower() == 'true'
    enable_nav = LaunchConfiguration('enable_nav').perform(context).lower() == 'true'
    pkg_eurobot = get_package_share_directory('eurobot_gazebo')
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_eurobot, 'launch', 'eurobot_world.launch.py')
        ),
        launch_arguments={'aruco': str(aruco_id), 'gui': LaunchConfiguration('gui')}.items(),
    )]

    if enable_detector:
        actions.append(
            Node(
                package='navegacion_vision',
                executable='overhead_aruco_detector',
                name='overhead_aruco_detector',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'source': 'ros',
                    'robot_aruco_id': aruco_id,
                    'camera_index': camera_index,
                    'calibration_file': calibration_file,
                    'robot_yaw_offset_deg': robot_yaw_offset_deg,
                    'show_debug': show_debug,
                }],
            )
        )

    if enable_nav:
        actions.append(
            Node(
                package='navegacion_vision',
                executable='vision_navigation',
                name='vision_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'robot_aruco_id': aruco_id,
                    'min_linear_vel': 0.05,
                    'min_angular_vel': 0.15,
                }],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='true',
            description='Solo se admite true para Gazebo',
        ),
        DeclareLaunchArgument(
            'aruco', default_value='56',
            description='ID del ArUco (51-59) que lleva el robot encima',
        ),
        DeclareLaunchArgument(
            'camera_index', default_value='0',
            description='Valor heredado. Gazebo suministra las imágenes',
        ),
        DeclareLaunchArgument(
            'calibration_file', default_value='',
            description='Ruta a CameraModel.yml para cámara USB (opcional)',
        ),
        DeclareLaunchArgument(
            'robot_yaw_offset_deg', default_value='180.0',
            description='Desfase angular en grados entre el eje +X del ArUco y el frente del robot',
        ),
        DeclareLaunchArgument(
            'show_debug', default_value='true',
            description='Mostrar ventana OpenCV con los ArUcos detectados y la orientación',
        ),
        DeclareLaunchArgument(
            'enable_detector', default_value='true',
            description='false para omitir el detector simulado',
        ),
        DeclareLaunchArgument(
            'enable_nav', default_value='true',
            description='false para probar solo la detección simulada',
        ),
        DeclareLaunchArgument(
            'launch_jetbot', default_value='false',
            description='Argumento heredado sin efecto en el modo simulado',
        ),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
