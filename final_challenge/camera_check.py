#!/usr/bin/env python3

import rclpy
import math
import numpy as np
from rclpy.node import Node
from aruco_opencv_msgs.msg import ArucoDetection
import time

class ArucoExperiment(Node):
    def __init__(self):
        super().__init__('aruco_experiment_node')
        self.subscription = self.create_subscription(
            ArucoDetection,
            '/aruco_detections',
            self.aruco_callback,
            10)

        self.get_logger().info("Nodo de experimento iniciado.")

        self.max_repeticiones = 3
        self.duracion_muestreo = 5
        self.resultados = {}
        self.errores_sist = {}

        self.tomar_muestras = False
        self.contando = False
        self.inicio_tiempo = None

        self.dist_actual = None
        self.ang_actual = None
        self.ang_aruco = None
        self.dist_real_actual = None
        self.muestras_dist = []
        self.muestras_ang = []
        self.repeticion_actual = 0

        self.experimento_terminado = False

    def transform_pose_camera_to_robot(self, x, y, z):
        p_cam = np.array([[x], [y], [z]])
        R = np.array([
            [ 0,  0,  1],
            [-1, 0,  0],
            [ 0, -1,  0]
        ])
        T = np.array([[0.07], [0.0], [0.07]])
        p_robot = R @ p_cam + T
        return p_robot[0, 0], p_robot[1, 0], p_robot[2, 0]

    def aruco_callback(self, msg):
        if not self.tomar_muestras or self.repeticion_actual >= self.max_repeticiones:
            return

        for marker in msg.markers:
            px, py, pz = marker.pose.position.x, marker.pose.position.y, marker.pose.position.z
            x_r, y_r, _ = self.transform_pose_camera_to_robot(px, py, pz)
            dist = np.sqrt(x_r**2 + y_r**2)
            ang = math.atan2(y_r, x_r)

            if not self.contando:
                self.contando = True
                self.inicio_tiempo = time.time()
                self.muestras_dist.clear()
                self.muestras_ang.clear()
                self.get_logger().info(f"  Repetición {self.repeticion_actual+1}: comenzando...")

            self.muestras_dist.append(dist)
            self.muestras_ang.append(ang)

            if time.time() - self.inicio_tiempo >= self.duracion_muestreo:
                self.procesar_repeticion()

    def procesar_repeticion(self):
        self.contando = False
        self.repeticion_actual += 1

        var_d = np.var(self.muestras_dist, ddof=1)
        var_a = np.var(self.muestras_ang, ddof=1)
        stdev_d = np.std(self.muestras_dist, ddof=1)
        stdev_a = np.std(self.muestras_ang, ddof=1)
        media_d = np.mean(self.muestras_dist)

        error_sist = media_d - self.dist_real_actual
        print(f"stdev dist: {stdev_d:.6f} | stdev ang: {stdev_a:.6f} | Error sist: {error_sist:.4f} m")

        key = (self.dist_actual, self.ang_actual, self.ang_aruco)
        if key not in self.resultados:
            self.resultados[key] = []
        self.resultados[key].append(np.array([var_d, var_a]))

        if key not in self.errores_sist:
            self.errores_sist[key] = []
        self.errores_sist[key].append(error_sist)

        self.get_logger().info(f"  Repetición {self.repeticion_actual} - Varianza Dist: {var_d:.6f}, Ángulo: {math.degrees(var_a):.4f}°²")

        if self.repeticion_actual >= self.max_repeticiones:
            self.tomar_muestras = False
            self.get_logger().info("  Punto completado.")

    def set_nuevo_punto(self, distancia, angulo_deg, orientacion_aruco, dist_real_ref):
        self.dist_actual = round(distancia, 3)
        self.ang_actual = round(math.radians(angulo_deg), 4)
        self.ang_aruco = round(math.radians(orientacion_aruco), 4)
        self.dist_real_actual = round(dist_real_ref, 3)
        self.repeticion_actual = 0
        self.tomar_muestras = True
        self.contando = False
        self.get_logger().info(f"  Nuevo objetivo: {self.dist_actual} m, {angulo_deg}° (ArUco orientado a {orientacion_aruco}°)")

    def mostrar_resultados(self):
        print("\n📊 Varianzas individuales por repetición:")
        for key, var_list in self.resultados.items():
            d, a, o = key
            print(f"\n🔹 Punto (Dist: {d} m, Ángulo: {math.degrees(a):.1f}°, Ori. ArUco: {math.degrees(o):.1f}°):")
            for i, var in enumerate(var_list):
                print(f"    Repetición {i+1}: Var Dist: {var[0]:.6f}, Var Áng: {math.degrees(var[1]):.4f}°²")

        print("\n📉 Promedios por punto:")
        distancias = []
        vars_dist = []
        vars_ang = []

        for key, var_list in self.resultados.items():
            d, a, o = key
            media = np.mean(np.stack(var_list), axis=0)
            print(f"      (Dist: {d} m, Ángulo: {math.degrees(a):.1f}°, Ori: {math.degrees(o):.1f}°) → Prom Var Dist: {media[0]:.6f}, Var Áng: {math.degrees(media[1]):.4f}°²")
            distancias.append(d)
            vars_dist.append(media[0])
            vars_ang.append(media[1])

        if len(distancias) >= 2:
            m_dist, b_dist = np.polyfit(distancias, vars_dist, 1)
            m_ang, b_ang = np.polyfit(distancias, vars_ang, 1)

            print("\n📈 Modelo lineal ajustado (Varianza vs Distancia):")
            print(f"    - Distancia: Var = {m_dist:.6f} * d + {b_dist:.6f}")
            print(f"    - Ángulo   : Var = {m_ang:.6f} * d + {b_ang:.6f}")
        else:
            print("\n❗ No hay suficientes puntos para calcular una regresión lineal.")

        print("\n📐 Errores sistemáticos promedio por punto:")
        for key, lista_errores in self.errores_sist.items():
            d, a, o = key
            error_medio = np.mean(lista_errores)
            print(f"      (Dist: {d} m, Ángulo: {math.degrees(a):.1f}°) → Error Sist. Prom: {error_medio:.4f} m")

def main(args=None):
    rclpy.init(args=args)
    node = ArucoExperiment()

    try:
        while not node.experimento_terminado:
            z = float(input("  Distancia Z desde cámara al ArUco (m): "))
            x = float(input("  Offset X desde cámara al ArUco (m): "))
            o = float(input("  Orientación del ArUco respecto a la cámara (grados): "))

            # Convertir punto desde cámara a robot
            x_r, y_r, _ = node.transform_pose_camera_to_robot(x, 0.0, z)
            dist = math.sqrt(x_r**2 + y_r**2)
            ang = math.atan2(y_r, x_r)

            print("\n Calculado respecto al robot:")
            print(f"    Distancia euclidiana esperada: {dist:.3f} m")
            print(f"    Ángulo desde robot           : {math.degrees(ang):.1f}°")
            print(" Esta distancia se usará como referencia para calcular error sistemático.\n")

            comenzar = input("¿Comenzar toma de muestras? (s/n): ").lower()
            if comenzar != 's':
                continue

            node.set_nuevo_punto(dist, math.degrees(ang), o, dist)

            while node.tomar_muestras:
                rclpy.spin_once(node, timeout_sec=0.1)

            otra = input("¿Deseas medir otro punto? (s/n): ").lower()
            if otra != 's':
                break

        node.mostrar_resultados()

    except KeyboardInterrupt:
        print("Interrupción del usuario.")

    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

