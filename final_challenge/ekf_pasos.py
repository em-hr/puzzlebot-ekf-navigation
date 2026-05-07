#!/usr/bin/env python3

import rclpy
import math
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from aruco_opencv_msgs.msg import ArucoDetection
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class EKFLocalization(Node):
    def __init__(self):
        super().__init__('localization_ekf')
        self.get_logger().info('Nodo EKF iniciado (predicción activa)')

        # Declaración del parámetro para controlar uso de tiempo simulado
        self.use_sim_time = self.get_parameter("use_sim_time").get_parameter_value().bool_value if self.has_parameter("use_sim_time") else False

        #qos
        qos_best_effort = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        depth=10
        )

        # Parámetros físicos del robot
        self.r = 0.0505   # Radio de rueda (m)
        self.l = 0.183    # Distancia entre ruedas (m)

        # Estado inicial y matriz de covarianza
        self.mu = np.zeros((3, 1))  # x, y, theta
        self.Sigma = np.diag([1e-4, 1e-4, 1e-8])  # Pequeña incertidumbre inicial

        # Velocidades de las ruedas
        self.wr = 0.0
        self.wl = 0.0


        # Diccionario de posiciones conocidas de los ArUcos
        self.known_markers = {
            #0: (1.15, 0.0),
            1: (-1.5, 0.15),
            2: (1.3, -0.15),
            3: (0.0, -1.03),
            4: (0.0, 1.03),
            5: (-1.5, -0.15)
        }

        
        # Tiempo
        self.sim_time = 0.0
        self.tk_1 = 0.0
        self.first_time = True

        # MATRICES DE RUIDO
        sig_wr = 0.1   # Ruido encoder rueda derecha
        sig_wl = 0.1   # Ruido encoder rueda izquierda
        self.L = np.array([[sig_wr, 0], [0, sig_wl]])  #Matriz de propagación
        #Last stable ambos encoder 0.1
        
        
        
        #Matriz R de ruido de observación: distancia m, ángulo rad
        
        self.R = np.array([[0.0052, 0.003],[0.003, 0.00748]]) #Experimental  + adjustment
        #self.R = np.array([[0.0061, 0.0022],[0.0022, 0.008]]) #Sorta heuristic, LAST STABLE
        #self.R = np.array([[0.000013, 0.003],[0.003, 0.000548]])#Full experimental
        #Last stable 0.0001, np.radians(1.5)
       
       
        # Publicadores
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10) 
        self.tf_broadcaster = TransformBroadcaster(self)
        self.residue_pub = self.create_publisher(Float32, '/innovation', 10)
        
        # Subscripciones
        self.create_subscription(Float32, '/VelocityEncR', self.cb_wr, qos_best_effort)
        self.create_subscription(Float32, '/VelocityEncL', self.cb_wl, qos_best_effort)
        self.create_subscription(ArucoDetection, '/aruco_detections', self.aruco_callback, 10)

        # Solo usar /clock si estamos en modo simulado
        if self.use_sim_time:
            self.create_subscription(Clock, '/clock', self.cb_clock, 10)

        # Timer de integración
        self.create_timer(0.05, self.prediction_step)

    #Callback tiempo simulado
    def cb_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.first_time:
            self.tk_1 = self.sim_time
            self.first_time = False

    #Callbacks llantas
    def cb_wr(self, msg): 
        self.wr = msg.data 
        #print("Velocity R received!" + str(self.wr))
    def cb_wl(self, msg): 
        self.wl = msg.data
        #print("Velocity L received!" + str(self.wl))
        
        
    #Observación    
    def aruco_callback(self, msg: ArucoDetection):
        if len(msg.markers) == 0:
            self.get_logger().info("No se detectaron ArUcos.")
            return

        for marker in msg.markers:
            marker_id = marker.marker_id
            px = marker.pose.position.x
            py = marker.pose.position.y
            pz = marker.pose.position.z

            x_r, y_r, z_r = self.transform_pose_camera_to_robot(px, py, pz)

            d_k = np.sqrt(x_r**2 + y_r**2)
            alpha_k = np.arctan2(y_r, x_r)

            angulo_max = math.radians(75)
            distancia_max = 2.5
            #if abs(alpha_k) > angulo_max or d_k > distancia_max
            if d_k > distancia_max:
                self.get_logger().info(f"Ignorando ArUco {marker_id}: fuera de rango [α={math.degrees(alpha_k):.1f}°, d={d_k:.2f}m]")
                continue
            
            z_k = np.array([[d_k], [alpha_k]])
            y_k = self.compute_yk(marker_id)
            self.get_logger().info(f"🤖 Cree que el ArUco {marker_id} está a {d_k:.3f} m y {math.degrees(alpha_k):.2f}° relativo a mí")
            if y_k is None:
                return

            residual = z_k - y_k
            residual[1, 0] = math.atan2(math.sin(residual[1, 0]), math.cos(residual[1, 0]))

            G_k = self.compute_Gk(marker_id)
            if G_k is None:
                return
           
            S = G_k @ self.Sigma @ G_k.T + self.R
            K_k = self.Sigma @ G_k.T @ np.linalg.inv(S)

            self.mu = self.mu + K_k @ residual
            self.mu[2, 0] = math.atan2(math.sin(self.mu[2, 0]), math.cos(self.mu[2, 0]))

            I = np.eye(3)
            self.Sigma = (I - K_k @ G_k) @ self.Sigma

            msg_res = Float32()
            msg_res.data = float(np.linalg.norm(residual))
            self.residue_pub.publish(msg_res)
            
            #self.get_logger().info(f"[DEBUG] z_k (obs real): {z_k.flatten()}")
            #self.get_logger().info(f"[DEBUG] y_k (obs esperada): {y_k.flatten()}")
            #self.get_logger().info(f"[DEBUG] Residual: {(z_k - y_k).flatten()}")

    #Predicción
    def prediction_step(self):
        if self.first_time:
            if self.use_sim_time:
                t = self.sim_time
            else:
                t = self.get_clock().now().nanoseconds * 1e-9
            self.tk_1 = t
            self.first_time = False
            return

        if self.use_sim_time:
            t = self.sim_time
        else:
            now = self.get_clock().now()
            t = now.nanoseconds * 1e-9

        dt = t - self.tk_1
        if dt <= 0.0:
            return
        self.tk_1 = t

        v = (self.r / 2.0) * (self.wr + self.wl)
        w = (self.r / self.l) * (self.wr - self.wl)
        theta = self.mu[2, 0]

        self.mu[0, 0] += dt * v * math.cos(theta)
        self.mu[1, 0] += dt * v * math.sin(theta)
        self.mu[2, 0] += dt * w
        self.mu[2, 0] = math.atan2(math.sin(self.mu[2, 0]), math.cos(self.mu[2, 0]))

        H = np.array([
            [1, 0, -dt * v * math.sin(theta)],
            [0, 1,  dt * v * math.cos(theta)],
            [0, 0, 1]
        ])

        V = np.array([
            [self.r * math.cos(theta) * dt / 2.0, self.r * math.cos(theta) * dt / 2.0],
            [self.r * math.sin(theta) * dt / 2.0, self.r * math.sin(theta) * dt / 2.0],
            [self.r * dt / (2.0 * self.l), -self.r * dt / (2.0 * self.l)]
        ])

        Qk = V @ self.L @ V.T
        self.Sigma = H @ self.Sigma @ H.T + Qk

        self.publish_odom(t)

    def transform_pose_camera_to_robot(self, x, y, z):
        p_cam = np.array([[x], [y], [z]])

        
        #Rotacion de la camara al puzzlebot
        R = np.array([
            [ 0,  0,  1],
            [-1, 0,  0],
            [ 0, -1,  0]
        ])
        #Traslación de la camara al puzzlebot
        T = np.array([[0.07], [0.0], [0.07]])
        p_robot = R @ p_cam + T
        return p_robot[0, 0], p_robot[1, 0], p_robot[2, 0]
 
 
    #Error de observación
    def compute_yk(self, marker_id):
        if marker_id not in self.known_markers:
            self.get_logger().warn(f"ID {marker_id} no conocido")
            return None
        x_mi, y_mi = self.known_markers[marker_id]
        x_k = self.mu[0, 0]
        y_k = self.mu[1, 0]
        theta_k = self.mu[2, 0]
        delta_x = x_mi - x_k
        delta_y = y_mi - y_k
        d_hat = np.sqrt(delta_x**2 + delta_y**2)
        alpha_hat = np.arctan2(delta_y, delta_x) - theta_k
        alpha_hat = math.atan2(math.sin(alpha_hat), math.cos(alpha_hat))
        return np.array([[d_hat], [alpha_hat]])


    #Jacobiano de observación
    def compute_Gk(self, marker_id):
        if marker_id not in self.known_markers:
            return None
        x_mi, y_mi = self.known_markers[marker_id]
        x_k = self.mu[0, 0]
        y_k = self.mu[1, 0]
        delta_x = x_mi - x_k
        delta_y = y_mi - y_k
        q = delta_x**2 + delta_y**2
        sqrt_q = np.sqrt(q)
        return np.array([
            [-delta_x / sqrt_q, -delta_y / sqrt_q, 0],
            [delta_y / q,      -delta_x / q,      -1]
        ])
 
    #Publicando odom
    def publish_odom(self, t):
        odom = Odometry()
        stamp = Time()
        stamp.sec = int(t)
        stamp.nanosec = int((t - stamp.sec) * 1e9)
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = self.mu[0, 0]
        odom.pose.pose.position.y = self.mu[1, 0]
        qx, qy, qz, qw = quaternion_from_euler(0, 0, self.mu[2, 0])
        odom.pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)

        cov = [0.0]*36 
        cov[0] = self.Sigma[0,0]
        cov[1] = self.Sigma[0,1]
        cov[5] = self.Sigma[0,2]
        cov[6] = self.Sigma[1,0]
        cov[7] = self.Sigma[1,1]
        cov[11] = self.Sigma[1,2]
        cov[30] = self.Sigma[2,0]
        cov[31] = self.Sigma[2,1]
        cov[35] = self.Sigma[2,2]
        odom.pose.covariance = cov

        self.odom_pub.publish(odom)
        #print("Odom published!")
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = self.mu[0, 0]
        tf.transform.translation.y = self.mu[1, 0]
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

def main(args=None):
    rclpy.init(args=args)
    nodeh = EKFLocalization()
    try:
        rclpy.spin(nodeh)
    except Exception as error:
        print(error)
    except KeyboardInterrupt:
        print("Thou shalt not know where thy stand anymore...")

if __name__ == "__main__":
    main()

