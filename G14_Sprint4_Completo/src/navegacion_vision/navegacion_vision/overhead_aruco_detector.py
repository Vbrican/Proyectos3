"""Nodo detector de marcadores ArUco desde cámara cenital (PBI 4.1 y base de PBI 4.3).

Soporta dos fuentes de vídeo mediante el parámetro 'source':
  - 'ros': se suscribe a /overhead_camera/image_raw y /overhead_camera/camera_info (Gazebo).
  - 'usb': lee de cámara USB con OpenCV (robot real) y carga calibración si existe.

Usa los 4 ArUco fijos del tablero Eurobot (20, 21, 22, 23) para calibrar automáticamente
la proyección de píxeles a coordenadas del tablero (3x2 m), corrigiendo paralaje en 3D
para la altura del ArUco del robot (51-59).

Publica un topic por cada ArUco detectado:
    /overhead_camera/aruco_<ID>  (geometry_msgs/PoseStamped)
y destruye el publicador si el marcador deja de detectarse durante 'marker_timeout' s.
"""

import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


# Posiciones oficiales (x, y, z) en metros de los 4 ArUco fijos del tablero Eurobot
BOARD_ARUCO_COORDS = {
    20: (0.6, 1.4, 0.0),
    21: (2.4, 1.4, 0.0),
    22: (0.6, 0.6, 0.0),
    23: (2.4, 0.6, 0.0),
}

ROBOT_ARUCO_IDS = set(range(51, 60))


def _create_aruco_detector():
    """Crea un detector compatible con OpenCV 4.5 (Ubuntu 22.04) y OpenCV 4.7+/5.x."""
    if hasattr(cv2.aruco, 'getPredefinedDictionary'):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    else:
        dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_100)

    if hasattr(cv2.aruco, 'ArucoDetector'):
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda img: detector.detectMarkers(img)

    params = cv2.aruco.DetectorParameters_create()
    return lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _imgmsg_to_bgr(msg: Image) -> np.ndarray:
    """Convierte sensor_msgs/Image a BGR sin usar cv_bridge (compatible con NumPy 1.x y 2.x)."""
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))
    if enc in ('rgb8', 'bgr8'):
        img = raw[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = raw[:, :msg.width * 4].reshape((msg.height, msg.width, 4))
        code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc == 'mono8':
        img = raw[:, :msg.width].reshape((msg.height, msg.width))
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Encoding de imagen no soportado: {msg.encoding}')


class OverheadArucoDetector(Node):
    def __init__(self):
        super().__init__('overhead_aruco_detector')

        # Parámetros configurables
        self.declare_parameter('source', 'ros')  # 'ros' (Gazebo) o 'usb' (real)
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('camera_info_topic', '/overhead_camera/camera_info')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('usb_width', 1280)
        self.declare_parameter('usb_height', 720)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('robot_aruco_id', 56)
        self.declare_parameter('aruco_order', [20, 21, 23, 22])
        self.declare_parameter('goal_tolerance', 0.12)
        self.declare_parameter('pause_at_goal', 1.0)
        self.declare_parameter('robot_aruco_height', 0.17)  # Altura del ArUco sobre el tablero (m)
        self.declare_parameter('robot_yaw_offset_deg', 180.0)  # Ajuste de orientación del ArUco del robot
        self.declare_parameter('marker_timeout', 1.0)  # Segundos sin verlo para eliminar topic
        self.declare_parameter('show_debug', True)

        self.source = self.get_parameter('source').get_parameter_value().string_value
        self.robot_aruco_id = int(self.get_parameter('robot_aruco_id').value)
        self.aruco_order = [int(i) for i in self.get_parameter('aruco_order').value]
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.pause_at_goal = float(self.get_parameter('pause_at_goal').value)
        self.robot_aruco_height = float(self.get_parameter('robot_aruco_height').value)
        self.robot_yaw_offset_rad = math.radians(
            float(self.get_parameter('robot_yaw_offset_deg').value)
        )
        self.marker_timeout = float(self.get_parameter('marker_timeout').value)
        self.show_debug = bool(self.get_parameter('show_debug').value)

        self.detect_markers = _create_aruco_detector()

        # Intrínsecos de cámara (desde CameraInfo en Gazebo o YAML en USB)
        self.camera_matrix = None
        self.dist_coeffs = None

        # Calibración extrínseca respecto al tablero (actualizada cuando se ven los 4 ArUco 20-23)
        self.R_cam_board = None
        self.t_cam_board = None
        self.cam_pos_board = None
        self.homography = None
        self.board_calibrated = False

        # Publicadores dinámicos por ID: {marker_id: Publisher}
        self.aruco_pubs = {}
        self.last_seen = {}

        # Publicador del objetivo actual que la cámara ordena al robot
        self.target_pub = self.create_publisher(PoseStamped, '/overhead_camera/target_aruco', 10)
        self.board_coords = {}  # {20..23: (x, y)} detectados en el tablero
        self.center_coords = None
        self.mission_targets = []  # lista de (etiqueta, clave)
        self.target_idx = 0
        self.mission_state = 'WAIT_MARKERS'  # WAIT_MARKERS -> ACTIVE -> PAUSING -> DONE
        self.pause_until = 0.0
        self.last_robot_xy = None
        self.detected_pixels = {}  # {mid: (u, v)} para dibujar en la ventana debug

        # Timer de limpieza para hacer desaparecer topics de ArUcos no detectados
        self.cleanup_timer = self.create_timer(0.2, self._cleanup_lost_markers)

        if self.source == 'usb':
            self._init_usb_camera()
        else:
            self._init_ros_camera()

    def _init_ros_camera(self):
        image_topic = self.get_parameter('image_topic').value
        info_topic = self.get_parameter('camera_info_topic').value

        self.create_subscription(CameraInfo, info_topic, self._camera_info_cb, 10)
        self.create_subscription(Image, image_topic, self._image_cb, 10)
        self.get_logger().info(
            f'Detector cenital iniciado (fuente ROS): {image_topic} | {info_topic}'
        )

    def _init_usb_camera(self):
        cal_file = self.get_parameter('calibration_file').value
        if cal_file and os.path.isfile(cal_file):
            fs = cv2.FileStorage(cal_file, cv2.FILE_STORAGE_READ)
            mtx = fs.getNode('cameraMatrix').mat()
            dist = fs.getNode('distCoeffs').mat()
            fs.release()
            if mtx is not None and dist is not None:
                self.camera_matrix = np.array(mtx, dtype=np.float64)
                self.dist_coeffs = np.array(dist, dtype=np.float64)
                self.get_logger().info(f'Calibración cargada desde {cal_file}')
            else:
                self.get_logger().warn(f'No se pudieron leer matrices en {cal_file}; se usará homografía 2D.')
        else:
            self.get_logger().info('Sin fichero de calibración USB; se usará homografía 2D con ArUcos 20-23.')

        cam_idx = int(self.get_parameter('camera_index').value)
        self.cap = cv2.VideoCapture(cam_idx)
        if not self.cap.isOpened():
            fallback = 1 if cam_idx == 0 else 0
            self.get_logger().warn(f'No se pudo abrir /dev/video{cam_idx}, probando índice {fallback}...')
            self.cap = cv2.VideoCapture(fallback)

        if not self.cap.isOpened():
            self.get_logger().error('G14 | Error al abrir la cámara USB.')
        else:
            req_w = int(self.get_parameter('usb_width').value)
            req_h = int(self.get_parameter('usb_height').value)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, req_w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, req_h)
            actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            self.get_logger().info(f'G14 | Cámara USB disponible ({actual_w}x{actual_h}).')

        self.usb_timer = self.create_timer(1.0 / 30.0, self._usb_timer_cb)

    def _camera_info_cb(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d, dtype=np.float64) if len(msg.d) > 0 else np.zeros(5)
            self.get_logger().info('G14 | Calibración intrínseca cargada desde /camera_info.')

    def _image_cb(self, msg: Image):
        frame = _imgmsg_to_bgr(msg)
        self._process_frame(frame)

    def _usb_timer_cb(self):
        if not hasattr(self, 'cap') or not self.cap.isOpened():
            return
        ret, frame = self.cap.read()
        if ret:
            self._process_frame(frame)

    def _update_board_calibration(self, detected_centers: dict):
        """Actualiza la pose 3D de la cámara y la homografía cuando se ven los 4 ArUcos 20-23."""
        if not all(mid in detected_centers for mid in BOARD_ARUCO_COORDS):
            return

        ids_order = [20, 21, 22, 23]
        img_pts = np.array([detected_centers[mid] for mid in ids_order], dtype=np.float64)
        obj_pts_3d = np.array([BOARD_ARUCO_COORDS[mid] for mid in ids_order], dtype=np.float64)
        obj_pts_2d = obj_pts_3d[:, :2]

        # 1. Homografía 2D (siempre disponible como respaldo)
        H, _ = cv2.findHomography(img_pts, obj_pts_2d)
        if H is not None:
            self.homography = H

        # 2. Pose 3D con solvePnP si tenemos intrínsecos (elimina error de paralaje en altura)
        if self.camera_matrix is not None:
            dist = self.dist_coeffs if self.dist_coeffs is not None else np.zeros(5)
            ok, rvec, tvec = cv2.solvePnP(
                obj_pts_3d, img_pts, self.camera_matrix, dist, flags=cv2.SOLVEPNP_ITERATIVE
            )
            if ok:
                R, _ = cv2.Rodrigues(rvec)
                self.R_cam_board = R
                self.t_cam_board = tvec.reshape(3)
                self.cam_pos_board = -R.T @ self.t_cam_board

        if not self.board_calibrated:
            self.board_calibrated = True
            modo = '3D (solvePnP)' if self.R_cam_board is not None else '2D (homografía)'
            self.get_logger().info(f'G14 | Calibración del tablero completada con los ArUcos 20 a 23 en modo {modo}.')

    def _pixel_to_board(self, u: float, v: float, z_height: float):
        """Proyecta un píxel (u, v) al plano horizontal Z = z_height en coordenadas del tablero."""
        if self.R_cam_board is not None and self.camera_matrix is not None:
            dist = self.dist_coeffs if self.dist_coeffs is not None else np.zeros(5)
            pt = np.array([[[u, v]]], dtype=np.float64)
            undist = cv2.undistortPoints(pt, self.camera_matrix, dist)
            ray_cam = np.array([undist[0, 0, 0], undist[0, 0, 1], 1.0], dtype=np.float64)
            ray_board = self.R_cam_board.T @ ray_cam

            if abs(ray_board[2]) > 1e-6:
                s = (z_height - self.cam_pos_board[2]) / ray_board[2]
                if s > 0.0:
                    p_board = self.cam_pos_board + s * ray_board
                    return float(p_board[0]), float(p_board[1]), float(z_height)

        if self.homography is not None:
            pt = np.array([[[u, v]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pt, self.homography)
            return float(mapped[0, 0, 0]), float(mapped[0, 0, 1]), float(z_height)

        # Si aún no están visibles los 4 ArUco del tablero, devolver coordenadas en píxeles
        return float(u), float(v), 0.0

    def _publish_marker(self, marker_id: int, x: float, y: float, z: float, yaw: float):
        if marker_id not in self.aruco_pubs:
            topic = f'/overhead_camera/aruco_{marker_id}'
            self.aruco_pubs[marker_id] = self.create_publisher(PoseStamped, topic, 10)
            self.get_logger().info(f'G14 | Se publica la detección en {topic}')

        self.last_seen[marker_id] = time.monotonic()

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'aruco_{marker_id}'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)

        self.aruco_pubs[marker_id].publish(msg)

    def _cleanup_lost_markers(self):
        now = time.monotonic()
        expired = [
            mid for mid, t_last in self.last_seen.items()
            if (now - t_last) > self.marker_timeout
        ]
        for mid in expired:
            pub = self.aruco_pubs.pop(mid, None)
            self.last_seen.pop(mid, None)
            if pub is not None:
                self.destroy_publisher(pub)
                self.get_logger().info(
                    f'G14 | ArUco {mid} fuera de detección. Se retira su publicador.'
                )

    def _update_and_publish_target(self, frame=None):
        """Gestiona la secuencia de ArUcos desde la cámara y publica /overhead_camera/target_aruco."""
        now = time.monotonic()

        if self.mission_state == 'WAIT_MARKERS':
            if all(m in self.board_coords for m in BOARD_ARUCO_COORDS) and self.last_robot_xy is not None:
                cx = sum(self.board_coords[m][0] for m in BOARD_ARUCO_COORDS) / 4.0
                cy = sum(self.board_coords[m][1] for m in BOARD_ARUCO_COORDS) / 4.0
                self.center_coords = (cx, cy)
                self.mission_targets = [(f'aruco_{m}', m) for m in self.aruco_order]
                self.mission_targets.append(('center', 'center'))
                self.target_idx = 0
                self.mission_state = 'ACTIVE'
                label, key = self.mission_targets[self.target_idx]
                gx, gy = self.center_coords if key == 'center' else self.board_coords[key]
                self.get_logger().info(
                    f'G14 | Primer punto del recorrido: {label} ({gx:.2f}, {gy:.2f})'
                )
            return

        if self.mission_state == 'DONE':
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'done'
            self.target_pub.publish(msg)
            return

        if self.mission_state == 'PAUSING':
            if now >= self.pause_until:
                self.target_idx += 1
                if self.target_idx >= len(self.mission_targets):
                    self.mission_state = 'DONE'
                    self.get_logger().info('G14 | Ruta visual completa: cuatro ArUcos y regreso al centro.')
                    msg = PoseStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'done'
                    self.target_pub.publish(msg)
                    return
                self.mission_state = 'ACTIVE'
                label, key = self.mission_targets[self.target_idx]
                gx, gy = self.center_coords if key == 'center' else self.board_coords[key]
                self.get_logger().info(
                    f'G14 | Siguiente punto: {label} ({gx:.2f}, {gy:.2f})'
                )
            else:
                # Durante la pausa seguimos publicando el objetivo actual (robot parado en él)
                label, key = self.mission_targets[self.target_idx]
                gx, gy = self.center_coords if key == 'center' else self.board_coords[key]
                self._publish_target_pose(label, gx, gy)
                return

        # Estado ACTIVE
        label, key = self.mission_targets[self.target_idx]
        gx, gy = self.center_coords if key == 'center' else self.board_coords[key]

        if self.last_robot_xy is not None:
            dist = math.hypot(gx - self.last_robot_xy[0], gy - self.last_robot_xy[1])
            if dist < self.goal_tolerance:
                self.get_logger().info(f'G14 | Llegada confirmada por cámara en {label} (dist={dist:.3f} m).')
                self.pause_until = now + self.pause_at_goal
                self.mission_state = 'PAUSING'

        self._publish_target_pose(label, gx, gy)

        # Dibujar objetivo activo en la ventana debug
        if self.show_debug and frame is not None:
            cv2.putText(
                frame,
                f'OBJETIVO -> {label} ({gx:.2f}, {gy:.2f})',
                (15, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
            )
            if key in self.detected_pixels and self.robot_aruco_id in self.detected_pixels:
                p_rob = tuple(int(v) for v in self.detected_pixels[self.robot_aruco_id])
                p_tgt = tuple(int(v) for v in self.detected_pixels[key])
                cv2.line(frame, p_rob, p_tgt, (0, 255, 255), 2)
                cv2.circle(frame, p_tgt, 14, (0, 255, 255), 3)

    def _publish_target_pose(self, label: str, x: float, y: float):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = label
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self.target_pub.publish(msg)

    def _process_frame(self, frame):
        corners, ids, _ = self.detect_markers(frame)
        self.detected_pixels = {}

        if ids is not None and len(ids) > 0:
            ids_flat = [int(i) for i in ids.flatten()]
            detected_centers = {}
            for idx, mid in enumerate(ids_flat):
                pts = corners[idx][0]
                detected_centers[mid] = (float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1])))
            self.detected_pixels = detected_centers

            # Calibrar tablero con los 4 ArUcos fijos (20-23) si están presentes
            self._update_board_calibration(detected_centers)

            if self.show_debug:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for idx, mid in enumerate(ids_flat):
                pts = corners[idx][0]  # [top-left, top-right, bottom-right, bottom-left]
                cu, cv_px = detected_centers[mid]

                z_height = self.robot_aruco_height if mid in ROBOT_ARUCO_IDS else 0.0
                x, y, z = self._pixel_to_board(cu, cv_px, z_height)

                # Orientación del marcador usando el vector esquina 0 -> esquina 1
                p0 = self._pixel_to_board(float(pts[0][0]), float(pts[0][1]), z_height)
                p1 = self._pixel_to_board(float(pts[1][0]), float(pts[1][1]), z_height)
                yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])

                if mid in ROBOT_ARUCO_IDS:
                    yaw = _normalize_angle(yaw + self.robot_yaw_offset_rad)

                if self.board_calibrated:
                    if mid in BOARD_ARUCO_COORDS:
                        self.board_coords[mid] = (x, y)
                    if mid == self.robot_aruco_id:
                        self.last_robot_xy = (x, y)

                self._publish_marker(mid, x, y, z, yaw)

                if self.show_debug:
                    label = f'ID {mid}: ({x:.2f}, {y:.2f})'
                    cv2.putText(
                        frame,
                        label,
                        (int(cu) - 40, int(cv_px) - 12),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (0, 255, 0),
                        2,
                    )
                    # Dibujar flecha de orientación en imagen para verificar el frente del robot
                    if mid in ROBOT_ARUCO_IDS:
                        edge_vec = pts[1] - pts[0]
                        cos_o = math.cos(-self.robot_yaw_offset_rad)
                        sin_o = math.sin(-self.robot_yaw_offset_rad)
                        rot_vec = np.array([
                            cos_o * edge_vec[0] - sin_o * edge_vec[1],
                            sin_o * edge_vec[0] + cos_o * edge_vec[1],
                        ])
                        tip = (int(cu + rot_vec[0]), int(cv_px + rot_vec[1]))
                        cv2.arrowedLine(frame, (int(cu), int(cv_px)), tip, (0, 0, 255), 2)

        if self.board_calibrated:
            self._update_and_publish_target(frame)

        if self.show_debug:
            status = 'TABLERO CALIBRADO' if self.board_calibrated else 'ESPERANDO ARUCOS 20-23...'
            color = (0, 255, 0) if self.board_calibrated else (0, 165, 255)
            cv2.putText(frame, status, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
            cv2.imshow('Camara Cenital - ArUco', frame)
            cv2.waitKey(1)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap is not None:
            self.cap.release()
        if self.show_debug:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OverheadArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
