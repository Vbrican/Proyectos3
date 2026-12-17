"""Nodo de navegación autónoma guiada por visión cenital (PBI 4.3).

El robot NO decide la secuencia de ArUcos: simplemente sigue el objetivo que
le indica la cámara cenital en tiempo real a través de:
  - /overhead_camera/aruco_<robot_aruco_id>  (pose actual del robot)
  - /overhead_camera/target_aruco            (objetivo actual ordenado por la cámara)

Funciona tanto en simulación (Gazebo) como en el robot real.
"""

import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node


def _quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


class VisionNavigationNode(Node):
    def __init__(self):
        super().__init__('vision_navigation')

        # Parámetros configurables
        self.declare_parameter('robot_aruco_id', 56)
        self.declare_parameter('target_topic', '/overhead_camera/target_aruco')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('goal_tolerance', 0.10)
        self.declare_parameter('align_threshold_deg', 25.0)
        self.declare_parameter('kp_linear', 0.6)
        self.declare_parameter('kp_angular', 1.5)
        self.declare_parameter('max_linear_vel', 0.20)
        self.declare_parameter('min_linear_vel', 0.05)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('min_angular_vel', 0.15)
        self.declare_parameter('robot_lost_timeout', 0.6)
        self.declare_parameter('yaw_offset_deg', 0.0)

        self.robot_aruco_id = int(self.get_parameter('robot_aruco_id').value)
        target_topic = self.get_parameter('target_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.align_enter = math.radians(float(self.get_parameter('align_threshold_deg').value))
        self.align_exit = self.align_enter * 0.5
        self.kp_lin = float(self.get_parameter('kp_linear').value)
        self.kp_ang = float(self.get_parameter('kp_angular').value)
        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.min_lin = float(self.get_parameter('min_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.min_ang = float(self.get_parameter('min_angular_vel').value)
        self.robot_lost_timeout = float(self.get_parameter('robot_lost_timeout').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))

        # Estado de percepciones recibidas de la cámara cenital
        self.robot_pose = None  # (x, y, yaw)
        self.robot_last_seen = 0.0
        self.current_target = None  # (label, x, y)
        self.mission_done = False

        self.rotating_in_place = True
        self.last_status_log = 0.0

        # Publicador de velocidad
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        # Suscripciones a la cámara cenital
        robot_topic = f'/overhead_camera/aruco_{self.robot_aruco_id}'
        self.create_subscription(PoseStamped, robot_topic, self._robot_cb, 10)
        self.create_subscription(PoseStamped, target_topic, self._target_cb, 10)

        # Bucle de control a 20 Hz
        self.control_timer = self.create_timer(0.05, self._control_loop)

        self.get_logger().info(
            f'G14 | Visión simulada activa. Topic de pose ({robot_topic}) '
            f'y objetivo de la cámara ({target_topic})...'
        )

    def _robot_cb(self, msg: PoseStamped):
        yaw = _normalize_angle(_quat_to_yaw(msg.pose.orientation) + self.yaw_offset)
        self.robot_pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        self.robot_last_seen = time.monotonic()

    def _target_cb(self, msg: PoseStamped):
        label = msg.header.frame_id or 'objetivo'
        if label == 'done':
            if not self.mission_done:
                self.mission_done = True
                self._publish_stop()
                self.get_logger().info('G14 | La cámara dio por concluida la ruta. Velocidad a cero.')
            return

        self.mission_done = False
        new_target = (label, msg.pose.position.x, msg.pose.position.y)
        if self.current_target is None or self.current_target[0] != label:
            self.rotating_in_place = True
            self.get_logger().info(
                f'G14 | Nuevo destino visual: {label} '
                f'({new_target[1]:.2f}, {new_target[2]:.2f})'
            )
        self.current_target = new_target

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    def _control_loop(self):
        now = time.monotonic()

        if self.mission_done:
            return

        if self.current_target is None or self.robot_pose is None:
            if now - self.last_status_log > 2.0:
                self.get_logger().info(
                    f'G14 | Cámara pendiente. Detección del ArUco {self.robot_aruco_id}: '
                    f'{"OK" if self.robot_pose else "NO"}, '
                    f'Objetivo: {"OK" if self.current_target else "NO"}'
                )
                self.last_status_log = now
            return

        # Seguridad: detener si se pierde temporalmente el ArUco del robot
        if (now - self.robot_last_seen) > self.robot_lost_timeout:
            self._publish_stop()
            if now - self.last_status_log > 1.5:
                self.get_logger().warn(
                    f'G14 | Pose caducada para el ArUco {self.robot_aruco_id}. Velocidad a cero.'
                )
                self.last_status_log = now
            return

        rx, ry, ryaw = self.robot_pose
        label, gx, gy = self.current_target

        dx = gx - rx
        dy = gy - ry
        dist = math.hypot(dx, dy)

        if dist < self.goal_tolerance:
            self._publish_stop()
            return

        target_yaw = math.atan2(dy, dx)
        angle_err = _normalize_angle(target_yaw - ryaw)

        # Histéresis para giro en el sitio vs avance con corrección
        if self.rotating_in_place and abs(angle_err) < self.align_exit:
            self.rotating_in_place = False
        elif not self.rotating_in_place and abs(angle_err) > self.align_enter:
            self.rotating_in_place = True

        cmd = Twist()
        if self.rotating_in_place:
            ang = self.kp_ang * angle_err
            if abs(ang) < self.min_ang:
                ang = math.copysign(self.min_ang, angle_err)
            cmd.linear.x = 0.0
            cmd.angular.z = _clamp(ang, -self.max_ang, self.max_ang)
        else:
            lin = self.kp_lin * dist * max(0.0, math.cos(angle_err))
            cmd.linear.x = _clamp(lin, self.min_lin, self.max_lin)
            cmd.angular.z = _clamp(self.kp_ang * angle_err, -self.max_ang, self.max_ang)

        self.cmd_pub.publish(cmd)

        if now - self.last_status_log > 1.5:
            self.get_logger().info(
                f'G14 | En ruta hacia {label} | robot=({rx:.2f},{ry:.2f},{math.degrees(ryaw):.0f}°) '
                f'| dist={dist:.2f}m | err_ang={math.degrees(angle_err):.0f}°'
            )
            self.last_status_log = now

    def destroy_node(self):
        if rclpy.ok():
            try:
                self._publish_stop()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    if os.environ.get('ROS_DOMAIN_ID') not in ('114', '115') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Usa el launch común en el dominio local 114.')
    rclpy.init(args=args)
    node = VisionNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
