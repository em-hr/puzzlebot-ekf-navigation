#!/usr/bin/env python3
import rclpy, math
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist
import numpy as np
import matplotlib.pyplot as plt
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy


class MotorAnalysis(Node):
    def __init__(self):
        super().__init__("motor_analysis")
        self.get_logger().info("motor analysis node started! ...")
        self.pub_cmd_vel = self.create_publisher(Twist, "cmd_vel", 1)
        
        
        qos_profile = QoSProfile(
            reliability = ReliabilityPolicy.BEST_EFFORT,
            durability = DurabilityPolicy.VOLATILE,
            depth = 1
        )
        
        self.vel_timer = self.create_timer(0.1, self.callback_pub_vel)
        self.timer = self.create_timer(10, self.callback_collect)
        self.sub_wr = self.create_subscription(Float32, "VelocityEncR", self.callback_wr, qos_profile)
        self.sub_wl = self.create_subscription(Float32, "VelocityEncL", self.callback_wl, qos_profile)

        self.wr_list = []
        self.wl_list = []
        self.vel_list = [0.025, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5]
        self.last_t =  self.get_clock().now()

        self.exp_number = 0 #Numero de experimento actual
        self.vel_pos = 0 #Posicion actual en la lista de velocidades

        self.experiment_wr = [] # lista de valores del experimento actual
        self.experiment_wl = []
        self.final_data_wr = [] # lista de valores de los experimentos
        self.final_data_wl = []

        self.cmd_vel = Twist()
        self.cmd_vel.linear.x = self.vel_list[self.vel_pos]
        self.pub_cmd_vel.publish(self.cmd_vel)

        self.w_desired = (self.vel_list[self.vel_pos]/0.0505)

        self.stop = 0

    def callback_wr(self, msg):
        self.w_desired = (self.vel_list[self.vel_pos]/0.0505)
        #print("Debug matematico")
        #print(self.w_desired)
        self.wr = msg.data
        if self.stop == 1:
            pass
        elif self.stop == 0:
            elapsed_time = (self.get_clock().now() - self.last_t).nanoseconds/1e9
            if elapsed_time > 5:
                w_des = self.w_desired
                self.wr_list.append(w_des - msg.data)

    def callback_wl(self, msg):
        self.wl = msg.data
        if self.stop == 1:
            pass
        elif self.stop == 0:
            elapsed_time = (self.get_clock().now() - self.last_t).nanoseconds/1e9
            if elapsed_time > 5:
                w_des = self.w_desired
                self.wl_list.append(w_des - msg.data)

    def callback_pub_vel(self):
        if self.stop == 1:
            self.cmd_vel.linear.x = 0.0
        elif self.stop == 0:
            self.cmd_vel.linear.x = self.vel_list[self.vel_pos]
        
        self.pub_cmd_vel.publish(self.cmd_vel)

    def callback_collect(self):
        
        if self.stop == 1:
            pass
        elif self.stop == 0:
            if self.wr_list is not None and self.wl_list is not None:
                sigmaWr_s, sigmaWl_s = np.std(self.wr_list, ddof = 1), np.std(self.wl_list, ddof = 1)
                sigmaWr_p, sigmaWl_p = np.std(self.wr_list), np.std(self.wl_list)
                
                muWr = np.mean(self.wr_list)
                print(f"mu wr = {muWr}")
                
                var_Wr_s, var_Wl_s = sigmaWr_s**2, sigmaWl_s**2
                var_Wr_p, var_Wl_p = sigmaWr_p**2, sigmaWl_p**2


                self.experiment_wr.append(var_Wr_s)
                self.experiment_wl.append(var_Wl_s)
                #print("-----------------------------------------------")
                #print(f"Last wr vel = {self.wr}, last wl vel {self.wl}")
                print(f"Experimento: {self.exp_number}, velocidad: {self.vel_list[self.vel_pos]}")
                #print(f"var wr = {self.experiment_wr}")
                #print(f"var wl = {self.experiment_wl}")
                #print("-----------------------------------------------")
                #print(self.wr_list)
                self.wr_list.clear()
                self.wl_list.clear()
                if not self.wr_list and not self.wl_list:
                    print("<empty list check")
                
                self.exp_number = self.exp_number + 1
                
                    
                
                if self.exp_number > 4: #4 para hacer 5 iteraciones (del 0 al 4)
                    self.exp_number = 0
                    
                    print("-----------------------------------------------")
                    print("-----------------------------------------------")
                    print("-----------------------------------------------")
                    
                    print(f"Last wr vel = {self.wr}, last wl vel {self.wl}")
                    print(f"velocidad: {self.vel_list[self.vel_pos]}")
                    print(f"var wr = {self.experiment_wr}")
                    print(f"var wl = {self.experiment_wl}")
                    
                    print("-----------------------------------------------")
                    print("-----------------------------------------------")
                    print("-----------------------------------------------")
                    print(self.final_data_wl)
                    self.experiment_wr.clear()
                    self.experiment_wl.clear()
                    
                    if not self.experiment_wr and not self.experiment_wl:
                    	print("vel clean")
                    	
                    self.vel_pos = self.vel_pos + 1

                self.last_t = self.get_clock().now()

def data_analysis(data_wr, data_wl, vel_list):
    mean_list_wr = []
    mean_list_wl = []

    print("<debug 1")
    print(data_wr)

    for experiment in data_wr:
        mean_list_wr.append(np.mean(experiment))

    for experiment in data_wl:
        mean_list_wl.append(np.mean(experiment))

    print("<debug 2")    
    print(mean_list_wr)

    print("wr variance mean= ", mean_list_wr)
    print("wl variance mean= ", mean_list_wl)

    plt.figure(figsize=(6, 4))
    plt.scatter(vel_list, mean_list_wr, color='blue', label='Data Points')
    m1, b1 = np.polyfit(vel_list,  mean_list_wr, 1)
    plt.plot(vel_list, [m1 * xi + b1 for xi in vel_list], color='red', label=f'Linear Fit: y={m1:.2f}x+{b1:.2f}')
    plt.xlabel('linear velocity')
    plt.ylabel('variance wr')
    plt.title('Scatter Plot with Linear Progression - Graph 1')
    plt.legend()
    plt.show()

    plt.figure(figsize=(6, 4))
    plt.scatter(vel_list, mean_list_wr, color='blue', label='Data Points')
    m2, b2 = np.polyfit(vel_list,  mean_list_wl, 1)
    plt.plot(vel_list, [m2 * xi + b2 for xi in vel_list], color='red', label=f'Linear Fit: y={m2:.2f}x+{b2:.2f}')
    plt.xlabel('linear velocity')
    plt.ylabel('variance wl')
    plt.title('Scatter Plot with Linear Progression - Graph 1')
    plt.legend()
    plt.show()



def main(args=None):
    rclpy.init(args=args)
    nodeh = MotorAnalysis()
    try:
        rclpy.spin(nodeh)
    except Exception as error:
        print(error)
    except KeyboardInterrupt:
        print("Node terminated by user")


if __name__ == "__main__":
    main()
