import cv2
import json
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CamaraCenital(Node):

    def __init__(self):
        super().__init__('camara_cenital')

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('gui', True)
        index = self.get_parameter('camera_index').value
        self.gui = self.get_parameter('gui').value
        self.camara = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not self.camara.isOpened():
            self.camara.release()
            raise RuntimeError(f'No se puede abrir la cámara USB /dev/video{index}.')
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(dic)
            self.buscar = self.detector.detectMarkers
        else:
            self.buscar = lambda imagen: cv2.aruco.detectMarkers(imagen, dic)

        self.publicadores = {}
        self.create_timer(0.1, self.leer)

    def leer(self):
        correcto, imagen = self.camara.read()

        if not correcto:
            return

        esquinas, ids, _ = self.buscar(imagen)
        visibles = set()

        if ids is not None:
            for identificador, esquina in zip(ids.flatten(), esquinas):

                identificador = int(identificador)

                x, y = np.mean(esquina.reshape(4, 2), axis=0)
                visibles.add(identificador)

                if identificador not in self.publicadores:
                    self.publicadores[identificador] = self.create_publisher(
                        String, f'/overhead_camera/aruco_{identificador}', 10)

                datos = {'id': identificador, 'x': int(x), 'y': int(y)}

                self.publicadores[identificador].publish(
                    String(data=json.dumps(datos)))

            if self.gui:
                cv2.aruco.drawDetectedMarkers(imagen, esquinas, ids)

        for identificador in list(self.publicadores):
            if identificador not in visibles:
                self.destroy_publisher(self.publicadores.pop(identificador))

        if self.gui:
            cv2.imshow('Camara cenital', imagen)
            cv2.waitKey(1)


def main():
    rclpy.init()
    nodo = CamaraCenital()

    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.camara.release()
        cv2.destroyAllWindows()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
