#Nodo de pick and place con navegación Bug0 con criterio de linea como condición de salida secundaria
#Emilio Hernández
#Julián Camargo
#Tecnológico de Monterrey 


#!/usr/bin/env/python3
import rclpy, math, tf_transformations
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from turtlesim.msg import Pose
from sensor_msgs.msg import LaserScan
from aruco_opencv_msgs.msg import ArucoDetection
import os, json, time
import numpy as np

class PuzzlebotStateMachine(Node):
    def __init__(self):
        super().__init__('puzzlebot_state_machine')
        self.get_logger().info('Your robot is now reactive nav and pick and place ready!')

        # Publishers
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, 'state', 10)
        self.servo_pub = self.create_publisher(Float32, '/ServoAngle', 10)
        self.next_point_pub = self.create_publisher(Bool, '/next_point', 10)

        # Subscribers
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(Pose, '/target', self.target_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.create_subscription(ArucoDetection, '/aruco_detections', self.aruco_callback, 10)

        # Inicializa el servo en posicion de recogida (abajo)
        self.servo_pub.publish(Float32(data=90.0))  # 90° = servo abajo (recoger)
        time.sleep(3)

        # Estado inicial
        self.current_pose = []
        self.state = 'go_to_point'
        self.prev_state = 'go_to_point'
        self.twist_msg = Twist()
        self.state_msg = String()

        self.pickBox = False
        self.placeBox = False
        self.first_time_flag = True
        self.home_flg = False
        self.home_flg2 = False
        self.scan_start = False

        self.aruco_visible = False
        self.last_aruco_angle = 0.0
        self.push_start_time = None

        self.front_distance = float('inf')
        self.direction = 'right'
        self.following_wall = False

        self.tolerance_to_obstacle = 0.3
        self.tolerance_to_desired_angle = 0.05
        self.epsilon = 0.05
        self.m_line_tolerance = 0.25

        self.kVp = 0.5
        self.kWp = 2.0
        self.tolerance_to_target = 0.05

        json_path = '/home/jules/ros2_ws/src/final_challenge/target_points/targets.json'
        with open(json_path, 'r') as file:
            data = json.load(file)
        self.pick_point = (data['targets'][0]['x'], data['targets'][0]['y'])
        self.place_point = (data['targets'][1]['x'], data['targets'][1]['y'])

        self.target_pose = list(self.pick_point)
        self.get_logger().info(f"Target inicial: {self.target_pose}")

        self.create_timer(0.1, self.state_machine)

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.current_pose = [x, y, yaw]

    def target_callback(self, msg):
        pass

    def lidar_callback(self, msg):
        ranges = list(msg.ranges)

        def safe_min(data):
            valid = [d for d in data if not math.isnan(d) and not math.isinf(d)]
            return min(valid) if valid else msg.range_max + 1.0  # valor alto si no hay datos válidos

        for i in range(len(ranges)):
            if ranges[i] > msg.range_max:
                ranges[i] = msg.range_max + 0.01
            if ranges[i] < msg.range_min:
                ranges[i] = msg.range_min - 0.01

        self.robot_view = {
            'front_right': safe_min(ranges[877:1013]),
            'right': safe_min(ranges[742:876]),
            'back': safe_min(ranges[337:741]),
            'left': safe_min(ranges[202:336]),
            'front_left': safe_min(ranges[67:201]),
            'front': safe_min(ranges[0:66] + ranges[1014:1080])  # combina ambos sectores frontales
        }

        self.front_distance = self.robot_view['front']

        if not self.scan_start:
            self.scan_start = True

    def aruco_callback(self, msg):
        if not self.home_flg:
            for marker in msg.markers:
                if marker.marker_id == 0:
                    x, y, z = marker.pose.position.x, marker.pose.position.y, marker.pose.position.z
                    x_r, y_r, _ = self.transform_pose_camera_to_robot(x, y, z)
                    self.last_aruco_angle = math.atan2(y_r, x_r)
                    self.aruco_visible = True
                    self.prev_state = self.state
                    self.state = 'aruco_align'
                    return
            self.aruco_visible = False

    def transform_pose_camera_to_robot(self, x, y, z):
        p_cam = np.array([[x], [y], [z]])
        R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        T = np.array([[0.07], [0.0], [0.07]])
        p_robot = R @ p_cam + T
        return p_robot[0, 0], p_robot[1, 0], p_robot[2, 0]

    def moveRobot(self, v, w):
        self.twist_msg.linear.x = v
        self.twist_msg.angular.z = w
        self.pub.publish(self.twist_msg)

    def at_target(self, type):
        dx = self.target_pose[0] - self.current_pose[0]
        dy = self.target_pose[1] - self.current_pose[1]
        if type == 0:
            return math.hypot(dx, dy) < self.tolerance_to_target
        elif type == 1:
            e_ang = math.atan2(dy, dx) - self.current_pose[2]
            e_ang = math.atan2(math.sin(e_ang), math.cos(e_ang))
            return abs(e_ang) < self.tolerance_to_desired_angle


    def go_to_goal(self, type):
        dx = self.target_pose[0] - self.current_pose[0]
        dy = self.target_pose[1] - self.current_pose[1]
        distance = math.hypot(dx, dy)
        angle = math.atan2(dy, dx) - self.current_pose[2]
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if type == 0:
            v = max(min(self.kVp * distance, 0.1), -0.1)
            w = max(min(self.kWp * angle, 0.5), -0.5)
        elif type == 1:
            w = max(min(self.kWp * angle, 0.5), -0.5)
            v = 0.0
        self.moveRobot(v, w)

    def stop_robot(self, pp):
        self.moveRobot(0.0, 0.0)
        if self.first_time_flag:
            print("Stoping robot")
        self.first_time_flag = False

        if pp == 'pick':
            self.get_logger().info('Picking box')
            self.servo_pub.publish(Float32(data=-90.0))
            time.sleep(4)
            self.target_pose = list(self.place_point)
            self.pickBox = True

        elif pp == 'place':
            self.get_logger().info("Placing box")
            self.servo_pub.publish(Float32(data=90.0))
            time.sleep(5)
            self.placeBox = True

    def isObstacleTooClose(self):
        self.x0 = self.current_pose[0]
        self.y0 = self.current_pose[1]
        distances = [self.robot_view.get("front_left"), self.robot_view.get("front_right"), self.robot_view.get("front")]
        min_dist = min(distances)
        if min_dist <= (self.tolerance_to_obstacle - self.epsilon):
            self.first_time_flag = True
            return True
        return False


    def follow_wall(self, direction):
        if self.first_time_flag:
            print("Following the wall")
        self.first_time_flag = False
        if direction == 'left':
            t2, r2 = math.radians(45), self.robot_view.get('front_left')
            t1, r1 = math.radians(90), self.robot_view.get('left')
        else:
            t2, r2 = math.radians(-45), self.robot_view.get('front_right')
            t1, r1 = math.radians(-90), self.robot_view.get('right')
        P1x, P1y = r1 * math.cos(t1), r1 * math.sin(t1)
        Ux_tan, Uy_tan = r2 * math.cos(t2) - P1x, r2 * math.sin(t2) - P1y
        norm = math.hypot(Ux_tan, Uy_tan)
        Ux_tan_n, Uy_tan_n = Ux_tan / norm, Uy_tan / norm
        dot = P1x * Ux_tan_n + P1y * Uy_tan_n
        Ux_per, Uy_per = P1x - dot * Ux_tan_n, P1y - dot * Ux_tan_n
        norm = math.hypot(Ux_per, Uy_per)
        Ux_per_n, Uy_per_n = Ux_per / norm, Uy_per / norm
        dwall, betha, Kfw = 0.3, 0.8, 0.99
        Ex_per, Ey_per = Ux_per - dwall * Ux_per_n, Uy_per - dwall * Uy_per_n
        angle_per = math.atan2(Ey_per, Ex_per)
        angle_tan = math.atan2(Uy_tan_n, Ux_tan_n)
        fw_angle = betha * angle_tan + (1 - betha) * angle_per
        fw_angle = math.atan2(math.sin(fw_angle), math.cos(fw_angle))
        V = 0.05 if abs(fw_angle) > 0.1 else 0.1
        w = Kfw * fw_angle
        self.moveRobot(V, w)

    def mLineAgain(self): #Conoció la linea del bug2 porque se ensañó con un obstaculo?
        x, y = self.current_pose[0], self.current_pose[1]
        x0, y0 = self.x0, self.y0
        xT, yT = self.target_pose[0], self.target_pose[1]
        A = yT - y0
        B = x0 - xT
        C = xT * y0 - yT * x0
        dist_to_line = abs(A * x + B * y + C) / math.sqrt(A**2 + B**2)
        if dist_to_line < self.m_line_tolerance:
            return True
        return False
    

    def obstacleCleared(self):
        front = self.robot_view.get("front", 10.0)
        if front > self.tolerance_to_obstacle + 0.1 :
            print("[INFO] Obstacle no longer detected in front")
            return True
        return False

    def state_machine(self):
        if len(self.current_pose) == 0:
            return
        
        if self.state == 'go_to_point':
            if self.isObstacleTooClose() and self.scan_start:
                self.state = 'follow_wall'
                return
            self.go_to_goal(0)
            if self.at_target(0):
                if self.home_flg == True:
                    self.state = 'go_to_angle'
                    self.target_pose = self.pick_point
                    self.home_flg = False
                    self.home_flg2 = True
                if not self.pickBox:
                    self.state = 'stop'
                    self.stop_robot('pick')
                    self.state = 'go_to_angle'
                elif self.pickBox and not self.placeBox:
                    self.state = 'stop'
                    self.stop_robot('place')
                    self.state = 'home'

        elif self.state == 'go_to_angle':
            self.go_to_goal(1)
            if self.at_target(1):
                if self.home_flg2 == True:
                    self.state = 'stop'
                    self.home_flg2 = False
                else:
                    self.state = 'go_to_point'

        elif self.state == 'follow_wall':
            if  self.obstacleCleared() or self.mLineAgain():
                self.state = 'go_to_point'
            else:
                self.follow_wall(self.direction)

        elif self.state == 'aruco_align':
            if self.aruco_visible:
                w = 2.0 * self.last_aruco_angle
                v = 0.08  
                self.moveRobot(v, w)
            else:
                self.get_logger().info("ArUco perdido, empujando")
                self.state = 'aruco_push'
                self.push_start_time = self.get_clock().now().nanoseconds * 1e-9

        elif self.state == 'aruco_push':
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.push_start_time < 2.0:
                self.moveRobot(0.03, 0.0)
            else:
                self.moveRobot(0.0, 0.0)
                self.state = 'stop'
                self.target_pose = self.pick_point
                self.stop_robot('pick')
                self.state = 'go_to_angle'
                
        elif self.state == 'stop':
            self.moveRobot(0.0, 0.0)

        elif self.state == 'home':
            self.moveRobot(-0.1, 0.0)
            time.sleep(3)
            self.target_pose = [0.0, 0.0]
            self.home_flg = True
            self.state = 'go_to_angle'


        self.state_msg.data = self.state
        self.pub_state.publish(self.state_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PuzzlebotStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("Finalizando nodo")
