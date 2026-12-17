"""Navegación métrica por visión cenital de I3L7 (G09, adaptación G14).

Lee únicamente los topics JSON (std_msgs/String) de la cámara cenital:
  - /overhead_camera/aruco_20..23  (4 objetivos del tablero; se memorizan para
                                    que no afecte que el robot los tape al llegar)
  - /overhead_camera/estado      (geometría y detección sellada del ArUco 56)

Ley de control diferencial proporcional a la distancia métrica d:
  - Giro en el sitio si |theta_e| > align_enter (hasta bajar de align_exit)
  - Avance corrigiendo rumbo: v = clamp(k_v * d * cos(theta_e), min_lin, max_lin),
                              w = clamp(factor_giro * k_w * theta_e, -max_ang, max_ang)
  - Llegada cuando d < goal_tolerance. Los píxeles se registran como referencia.

Publica velocidades en 'cmd_vel' (relativo -> /robot14/cmd_vel).
"""

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


BOARD_ARUCO_IDS = (20, 21, 22, 23)
CMD = '/robot14/cmd_vel'
MAX_AGE = 0.235
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def _norm(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('vision_navigation')

        # Parámetros configurables
        self.declare_parameter('robot_aruco_id', 56)
        self.declare_parameter('mover', False)
        mover = self.get_parameter('mover').value
        if mover and (self.get_namespace() != '/robot14' or os.environ.get('ROS_DOMAIN_ID') != '28'
                      or os.environ.get('ROS_LOCALHOST_ONLY') != '0'
                      or os.environ.get('G14_SPRINT4_ARMADO') != '1'):
            raise RuntimeError('Usa el launch común con mover:=true y driver G14 validado.')
        self.declare_parameter('aruco_order', [20, 21, 23, 22])
        self.declare_parameter('goal_tolerance', 0.06)      # umbral de llegada (m)
        self.declare_parameter('robot_aruco_height', 0.16)  # altura real del ArUco sobre el suelo (m)
        self.declare_parameter('pause_at_goal', 1.0)        # pausa en cada ArUco (s)
        self.declare_parameter('align_threshold_deg', 25.0)
        self.declare_parameter('k_v', 0.6)                  # m/s por metro
        self.declare_parameter('k_w', 1.5)                  # rad/s por rad
        self.declare_parameter('factor_giro', 1.0)          # +1 o -1 según sentido
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('max_linear_vel', 0.20)
        self.declare_parameter('min_linear_vel', 0.08)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('min_angular_vel', 0.25)
        self.declare_parameter('robot_lost_timeout', 0.6)

        self.robot_id = int(self.get_parameter('robot_aruco_id').value)
        self.order = [int(i) for i in self.get_parameter('aruco_order').value] + ['centro']
        self.goal_tol = float(self.get_parameter('goal_tolerance').value)
        self.robot_height = float(self.get_parameter('robot_aruco_height').value)
        self.pause_s = float(self.get_parameter('pause_at_goal').value)
        self.align_enter = math.radians(float(self.get_parameter('align_threshold_deg').value))
        self.align_exit = self.align_enter * 0.5
        self.k_v = float(self.get_parameter('k_v').value)
        self.k_w = float(self.get_parameter('k_w').value)
        self.factor_giro = float(self.get_parameter('factor_giro').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.min_lin = float(self.get_parameter('min_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.min_ang = float(self.get_parameter('min_angular_vel').value)
        self.lost_timeout = float(self.get_parameter('robot_lost_timeout').value)

        # Estado percibido únicamente desde la cámara cenital
        self.robot = None          # (x, y, yaw, u, v)
        self.robot_seen_t = 0.0
        self.board = {}            # {mid: (x, y, u, v)} memorizado (maneja oclusión)
        self.cam_pos = None        # (xc, yc, H) leído de /overhead_camera/estado
        self.last_stamp = 0
        self.capture_deadline = 0.0
        self.cam_robot_h = None    # altura_robot asumida por el servidor de cámara

        # Estado de la ruta
        self.idx = 0
        self.state = 'WAIT'        # WAIT -> ACTIVE -> PAUSING -> DONE
        self.pause_until = 0.0
        self.rotating = True
        self.last_log = 0.0

        self.cmd_pub = self.create_publisher(Twist, CMD, 1) if mover else None
        self.create_subscription(String, '/overhead_camera/estado', self._estado_cb, QOS)
        for mid in BOARD_ARUCO_IDS:
            self.create_subscription(
                String,
                f'/overhead_camera/aruco_{mid}',
                lambda msg, m=mid: self._board_cb(m, msg),
                QOS,
            )

        self.create_timer(0.05, self._loop)  # 20 Hz
        self.get_logger().info(
            f'G14 | Navegación visual del JetBot activa en "{self.get_namespace()}" '
            f'| ArUco={self.robot_id} | movimiento={mover}'
        )

    def _estado_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            sec, ns = d['stamp']
            stamp = int(sec)*10**9 + int(ns)
            if stamp <= self.last_stamp:
                return
            self.last_stamp = stamp
            age = (time.time_ns()-stamp)/1e9
            allowed_age = min(MAX_AGE, self.lost_timeout)
            if d.get('calibrada') is not True or age < -0.03 or age >= allowed_age:
                raise ValueError('estado oficial caducado o sin calibración')
            self.capture_deadline = time.monotonic()+allowed_age-max(age, 0.)
            cam = d.get('camara')
            h_cam = d.get('altura_robot')
            if cam and len(cam) == 3 and h_cam is not None:
                if self.cam_pos is None:
                    self.get_logger().info(
                        f'G14 | Cámara en {cam}. Altura configurada {h_cam} m, corregida a {self.robot_height} m.'
                    )
                self.cam_pos = (float(cam[0]), float(cam[1]), float(cam[2]))
                self.cam_robot_h = float(h_cam)
            robot, = [item for item in d['detecciones']
                      if item.get('id') == self.robot_id and item.get('topic') is True]
            self._robot_cb(robot)
        except (ValueError, KeyError, TypeError, OverflowError):
            self.robot = None
            self._stop()

    def _robot_cb(self, d):
        try:
            x, y = float(d['x']), float(d['y'])
            # Reproyección exacta por rayo 3D si la altura real del ArUco difiere de altura_robot
            if self.cam_pos is not None and self.cam_robot_h is not None:
                xc, yc, H = self.cam_pos
                denom = H - self.cam_robot_h
                if abs(denom) > 1e-3:
                    s = (H - self.robot_height) / denom
                    x = xc + s * (x - xc)
                    y = yc + s * (y - yc)
            self.robot = (
                x,
                y,
                _norm(float(d['yaw']) + self.yaw_offset),
                float(d['u']),
                float(d['v']),
            )
            if not all(math.isfinite(value) for value in self.robot):
                raise ValueError('pose no finita')
            self.robot_seen_t = time.monotonic()
        except (ValueError, KeyError, TypeError, OverflowError):
            self.robot = None
            self._stop()

    def _board_cb(self, mid: int, msg: String):
        try:
            d = json.loads(msg.data)
            coords = tuple(float(d[key]) for key in ('x', 'y', 'u', 'v'))
            if d.get('id') == mid and all(map(math.isfinite, coords)):
                self.board[mid] = coords
        except (ValueError, KeyError, TypeError):
            pass

    def _stop(self):
        if self.cmd_pub is not None:
            self.cmd_pub.publish(Twist())

    def _loop(self):
        now = time.monotonic()

        if self.state == 'DONE':
            return

        if self.cmd_pub is not None and (self.count_publishers(CMD) != 1
                                          or self.cmd_pub.get_subscription_count() != 1):
            self._stop()
            return

        if self.state == 'WAIT':
            missing = [m for m in BOARD_ARUCO_IDS if m not in self.board]
            if not missing and self.robot is not None:
                self.state = 'ACTIVE'
                self.rotating = True
                self.get_logger().info(f'G14 | Comienza el recorrido hacia {self.order[self.idx]}')
            elif now - self.last_log > 2.0:
                self.get_logger().info(
                    f'G14 | Esperando detecciones. Pose recibida={self.robot is not None}, faltan={missing}'
                )
                self.last_log = now
            return

        if self.state == 'PAUSING':
            self._stop()
            if now >= self.pause_until:
                self.idx += 1
                if self.idx >= len(self.order):
                    self.state = 'DONE'
                    self.get_logger().info('G14 | Ruta real completa: cuatro ArUcos y regreso al centro. Velocidad a cero.')
                    return
                self.state = 'ACTIVE'
                self.rotating = True
                self.get_logger().info(f'G14 | Nuevo destino: {self.order[self.idx]}')
            return

        # Seguridad: parar si se pierde el ArUco del robot
        if self.robot is None or now >= self.capture_deadline or (now - self.robot_seen_t) > self.lost_timeout:
            self._stop()
            if now - self.last_log > 1.5:
                self.get_logger().warn(f'G14 | Pose ausente o caducada para el ArUco {self.robot_id}. Velocidad a cero.')
                self.last_log = now
            return

        rx, ry, ryaw, ru, rv = self.robot
        target_id = self.order[self.idx]
        if target_id == 'centro':
            gx, gy = 1.5, 1.0
            err_px = None
        else:
            gx, gy, gu, gv = self.board[target_id]
            err_px = math.hypot(gu - ru, gv - rv)
        label = 'centro' if target_id == 'centro' else f'aruco_{target_id}'
        pixel_log = f' | err_px={err_px:.1f} px' if err_px is not None else ''

        # Distancia al objetivo (x, y ya corregidos por la cámara) y error en píxeles
        dist = math.hypot(gx - rx, gy - ry)
        angle_err = _norm(math.atan2(gy - ry, gx - rx) - ryaw)

        if dist < self.goal_tol:
            self._stop()
            self.get_logger().info(
                f'G14 | Llegada registrada en {label} | dist={dist:.3f} m{pixel_log}'
            )
            self.pause_until = now + self.pause_s
            self.state = 'PAUSING'
            return

        # Histéresis giro en sitio vs avance corrigiendo rumbo
        if self.rotating and abs(angle_err) < self.align_exit:
            self.rotating = False
        elif not self.rotating and abs(angle_err) > self.align_enter:
            self.rotating = True

        cmd = Twist()
        w = self.factor_giro * self.k_w * angle_err
        if self.rotating:
            if abs(w) < self.min_ang:
                w = math.copysign(self.min_ang, w)
            cmd.linear.x = 0.0
            cmd.angular.z = _clamp(w, -self.max_ang, self.max_ang)
        else:
            v = self.k_v * dist * max(0.0, math.cos(angle_err))
            cmd.linear.x = _clamp(v, self.min_lin, self.max_lin)
            cmd.angular.z = _clamp(w, -self.max_ang, self.max_ang)

        if self.cmd_pub is not None:
            self.cmd_pub.publish(cmd)

        if now - self.last_log > 0.5:
            self.get_logger().info(
                f'G14 | En ruta hacia {label} | dist={dist:.2f} m{pixel_log} '
                f'| err_ang={math.degrees(angle_err):.0f}° | v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}'
            )
            self.last_log = now

    def destroy_node(self):
        if rclpy.ok():
            try:
                self._stop()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisualServoingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
