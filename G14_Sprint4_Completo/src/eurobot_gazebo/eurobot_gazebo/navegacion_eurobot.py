import os

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

PUNTOS = [
    (0.6, 1.4),  # ArUco superior izquierdo
    (2.4, 1.4),  # ArUco superior derecho
    (2.4, 0.6),  # ArUco inferior derecho
    (0.6, 0.6),  # ArUco inferior izquierdo
    (1.5, 1.0)   # Centro
]


def main():
    if os.environ.get('ROS_DOMAIN_ID') not in ('114', '115') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Usa el launch común en el dominio local 114.')
    rclpy.init()
    nodo = Node('navegacion_eurobot', automatically_declare_parameters_from_overrides=True)
    cliente = ActionClient(nodo, NavigateToPose, '/navigate_to_pose')
    cliente.wait_for_server()
    # Nav2 y Gazebo pueden descubrirse antes de que estén disponibles reloj y TF.
    if nodo.has_parameter('use_sim_time') and nodo.get_parameter('use_sim_time').value:
        while rclpy.ok() and nodo.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(nodo, timeout_sec=0.1)

    for x, y in PUNTOS:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = nodo.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0

        futuro = cliente.send_goal_async(goal)
        rclpy.spin_until_future_complete(nodo, futuro)
        objetivo = futuro.result()

        if not objetivo.accepted:
            print('Destino rechazado:', x, y)
            break

        resultado = objetivo.get_result_async()
        rclpy.spin_until_future_complete(nodo, resultado)

        if resultado.result().status == GoalStatus.STATUS_SUCCEEDED:
            print('Destino alcanzado:', x, y, flush=True)
        else:
            print('Destino fallido:', x, y, flush=True)
            break

    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
