import os
import sys
import termios
import tty
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Int32MultiArray

def esperar_tecla(tecla_objetivo='j'):
    print(f"\nG14 | Para empezar, pulsa '{tecla_objetivo}' para iniciar la navegación (o 'q' para cancelar).", flush=True)
    fd = os.open('/dev/tty', os.O_RDONLY)
    config_anterior = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while True:
            tecla = os.read(fd, 1).decode('utf-8', errors='ignore').lower()
            if tecla == tecla_objetivo:
                print(f"\rG14 | Confirmación recibida. Tecla '{tecla_objetivo}' pulsada. Iniciando navegación...\n", flush=True)
                return True
            elif tecla in ('q', '\x03'):  # 'q' o Ctrl+C
                print("\rG14 | Inicio cancelado.\n", flush=True)
                return False
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, config_anterior)
        os.close(fd)

class NodoPublicadorObjetivo(Node):
    def __init__(self):
        super().__init__('publicador_objetivo')
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.navegando = False
        self.ultima_pose = None

        self.paso = 0
        self.timer = self.create_timer(4.0, self.secuencia)

    def secuencia(self):
        if self.navegando:
            return

        if self.paso == 0:
            self.publicar_pose_inicial()
            self.paso = 1
        elif self.paso == 1:
            self.publicar_objetivo(0.6,0.6)
        elif self.paso == 2:
           self.publicar_objetivo(0.6, 1.4)
        elif self.paso == 3:
            self.publicar_objetivo(2.4, 0.6)
        elif self.paso == 4:
            self.publicar_objetivo(2.4, 1.4)
        elif self.paso == 5:
            self.publicar_objetivo(1.5, 1.0)
        else:
            self.get_logger().info('G14 | Recorrido odométrico terminado.')
            self.timer.cancel()
            raise SystemExit


    def publicar_pose_inicial(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0

        msg.pose.pose.position.x = 1.5
        msg.pose.pose.position.y = 1.0
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0

        msg.pose.covariance = [
            0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.06853891909122467
        ]

        self.pub_init.publish(msg)
        self.get_logger().info('G14 | Pose inicial enviada a Nav2 en (1.5, 1.0)')

    def publicar_objetivo(self, x, y):
        self.navegando = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp.sec = 0
        goal_msg.pose.header.stamp.nanosec = 0

        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        theta_rad = math.radians(90.0)
        goal_msg.pose.pose.orientation.z = math.sin(theta_rad / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(theta_rad / 2.0)

        self._action_client.wait_for_server()
        future = self._action_client.send_goal_async(goal_msg, feedback_callback=self._feedback_cb)
        future.add_done_callback(self._goal_aceptado_cb)
        self.get_logger().info(f'G14 | Nuevo destino de Nav2: X={x}, Y={y}')

    def _goal_aceptado_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('G14 | Nav2 rechazó el objetivo. Se volverá a enviar.')
            self.navegando = False
            return
        goal_handle.get_result_async().add_done_callback(self._resultado_cb)

    def _resultado_cb(self, future):
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            if self.ultima_pose is not None:
                p = self.ultima_pose.position
                self.get_logger().info(f'G14 | Llegada confirmada por Nav2 en X={p.x:.3f}, Y={p.y:.3f}')
            else:
                self.get_logger().info('G14 | Nav2 confirmó la llegada.')
            self.navegando = False
            self.paso += 1
        else:
            self.get_logger().error('G14 | Se interrumpe el recorrido porque Nav2 no llegó al objetivo.')
            self.timer.cancel()
            raise SystemExit

    def _feedback_cb(self, msg):
        self.ultima_pose = msg.feedback.current_pose.pose

def main(args=None):
    rclpy.init(args=args)
    if esperar_tecla('j'):
        nodo = NodoPublicadorObjetivo()
        try:
            rclpy.spin(nodo)
        except SystemExit:
            pass
        finally:
            nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
