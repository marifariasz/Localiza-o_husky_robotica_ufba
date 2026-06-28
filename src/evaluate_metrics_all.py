#!/usr/bin/env python3
import rospy
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
import rospkg
import os

class EvaluateMetricsAll:
    def __init__(self):
        rospy.init_node('evaluate_metrics_all_node')
        
        # Lists to store data for plotting
        self.gt_x, self.gt_y = [], []
        self.m1_x, self.m1_y = [], []
        self.m2_x, self.m2_y = [], []
        self.m3_x, self.m3_y = [], []
        
        self.m1_errors, self.m2_errors, self.m3_errors = [], [], []
        self.m1_yaw_errors, self.m2_yaw_errors, self.m3_yaw_errors = [], [], []
        self.times = []
        
        self.start_time = None
        self.gt_x0, self.gt_y0 = None, None
        self.m1_x0, self.m1_y0 = None, None
        self.m2_x0, self.m2_y0 = None, None
        self.m3_x0, self.m3_y0 = None, None

        # Variables to hold latest messages
        self.latest_gt = None
        self.latest_m1 = None
        self.latest_m2 = None
        self.latest_m3 = None

        # Independent Subscribers
        rospy.Subscriber('/gazebo_ground_truth/odom', Odometry, self.gt_cb)
        rospy.Subscriber('/odometry/filtered_mode1', Odometry, self.m1_cb)
        rospy.Subscriber('/odometry/filtered_mode2', Odometry, self.m2_cb)
        rospy.Subscriber('/odometry/filtered_mode3', Odometry, self.m3_cb)
        
        # Timer to sample all topics at 10Hz
        rospy.Timer(rospy.Duration(0.1), self.timer_cb)

        rospy.on_shutdown(self.generate_report)
        rospy.loginfo("Metrics evaluator ALL started. Listening to Ground Truth e 3 EKFs.")
        rospy.loginfo("=== INSTRUCAO ===")
        rospy.loginfo("Mova o robo pelo cenario. Quando terminar, aperte Ctrl+C para gerar os graficos!")

    def gt_cb(self, msg): self.latest_gt = msg
    def m1_cb(self, msg): self.latest_m1 = msg
    def m2_cb(self, msg): self.latest_m2 = msg
    def m3_cb(self, msg): self.latest_m3 = msg

    def timer_cb(self, event):
        # Only process if we have received at least one message from everyone
        if not (self.latest_gt and self.latest_m1 and self.latest_m2 and self.latest_m3):
            return

        # Time tracking based on Ground Truth time
        t = self.latest_gt.header.stamp.to_sec()
        if self.start_time is None:
            self.start_time = t
            self.gt_x0 = self.latest_gt.pose.pose.position.x
            self.gt_y0 = self.latest_gt.pose.pose.position.y
            self.m1_x0 = self.latest_m1.pose.pose.position.x
            self.m1_y0 = self.latest_m1.pose.pose.position.y
            self.m2_x0 = self.latest_m2.pose.pose.position.x
            self.m2_y0 = self.latest_m2.pose.pose.position.y
            self.m3_x0 = self.latest_m3.pose.pose.position.x
            self.m3_y0 = self.latest_m3.pose.pose.position.y

        # Evitar tempos zerados do Gazebo antes de iniciar
        if t == 0: return

        self.times.append(t - self.start_time)
        
        # Relative positions
        gx = self.latest_gt.pose.pose.position.x - self.gt_x0
        gy = self.latest_gt.pose.pose.position.y - self.gt_y0
        self.gt_x.append(gx)
        self.gt_y.append(gy)
        
        ex1 = self.latest_m1.pose.pose.position.x - self.m1_x0
        ey1 = self.latest_m1.pose.pose.position.y - self.m1_y0
        self.m1_x.append(ex1)
        self.m1_y.append(ey1)
        
        ex2 = self.latest_m2.pose.pose.position.x - self.m2_x0
        ey2 = self.latest_m2.pose.pose.position.y - self.m2_y0
        self.m2_x.append(ex2)
        self.m2_y.append(ey2)
        
        ex3 = self.latest_m3.pose.pose.position.x - self.m3_x0
        ey3 = self.latest_m3.pose.pose.position.y - self.m3_y0
        self.m3_x.append(ex3)
        self.m3_y.append(ey3)
        
        # Calculate errors
        self.m1_errors.append(math.sqrt((ex1 - gx)**2 + (ey1 - gy)**2))
        self.m2_errors.append(math.sqrt((ex2 - gx)**2 + (ey2 - gy)**2))
        self.m3_errors.append(math.sqrt((ex3 - gx)**2 + (ey3 - gy)**2))
        
        # Orientation error (yaw)
        g_q = self.latest_gt.pose.pose.orientation
        _, _, g_yaw = euler_from_quaternion([g_q.x, g_q.y, g_q.z, g_q.w])
        
        q1 = self.latest_m1.pose.pose.orientation
        _, _, y1 = euler_from_quaternion([q1.x, q1.y, q1.z, q1.w])
        self.m1_yaw_errors.append(abs(math.atan2(math.sin(y1 - g_yaw), math.cos(y1 - g_yaw))))
        
        q2 = self.latest_m2.pose.pose.orientation
        _, _, y2 = euler_from_quaternion([q2.x, q2.y, q2.z, q2.w])
        self.m2_yaw_errors.append(abs(math.atan2(math.sin(y2 - g_yaw), math.cos(y2 - g_yaw))))
        
        q3 = self.latest_m3.pose.pose.orientation
        _, _, y3 = euler_from_quaternion([q3.x, q3.y, q3.z, q3.w])
        self.m3_yaw_errors.append(abs(math.atan2(math.sin(y3 - g_yaw), math.cos(y3 - g_yaw))))

    def generate_report(self):
        if len(self.times) == 0:
            rospy.logwarn("Nenhum dado recebido. Impossível gerar métricas.")
            rospy.logwarn(f"Status das inscrições:")
            rospy.logwarn(f"- Ground Truth (/gazebo_ground_truth/odom) recebido? {'Sim' if self.latest_gt else 'NAO'}")
            rospy.logwarn(f"- Modo 1 (/odometry/filtered_mode1) recebido? {'Sim' if self.latest_m1 else 'NAO'}")
            rospy.logwarn(f"- Modo 2 (/odometry/filtered_mode2) recebido? {'Sim' if self.latest_m2 else 'NAO'}")
            rospy.logwarn(f"- Modo 3 (/odometry/filtered_mode3) recebido? {'Sim' if self.latest_m3 else 'NAO'}")
            return
            
        rmse1 = math.sqrt(np.mean(np.array(self.m1_errors)**2))
        rmse2 = math.sqrt(np.mean(np.array(self.m2_errors)**2))
        rmse3 = math.sqrt(np.mean(np.array(self.m3_errors)**2))
        
        final1, final2, final3 = self.m1_errors[-1], self.m2_errors[-1], self.m3_errors[-1]
        yaw1, yaw2, yaw3 = np.mean(self.m1_yaw_errors)*180/math.pi, np.mean(self.m2_yaw_errors)*180/math.pi, np.mean(self.m3_yaw_errors)*180/math.pi
        
        rospy.loginfo("================ METRICAS FINAIS ===============")
        rospy.loginfo(f"Total de amostras: {len(self.times)}")
        rospy.loginfo("--- MODO 1 (Apenas Odom) ---")
        rospy.loginfo(f"RMSE: {rmse1:.4f} m | Erro Final: {final1:.4f} m | Erro Yaw Medio: {yaw1:.2f} graus")
        rospy.loginfo("--- MODO 2 (Odom + IMU) ---")
        rospy.loginfo(f"RMSE: {rmse2:.4f} m | Erro Final: {final2:.4f} m | Erro Yaw Medio: {yaw2:.2f} graus")
        rospy.loginfo("--- MODO 3 (+ GPS) ---")
        rospy.loginfo(f"RMSE: {rmse3:.4f} m | Erro Final: {final3:.4f} m | Erro Yaw Medio: {yaw3:.2f} graus")
        rospy.loginfo("================================================")
        
        # Plotting the results
        plt.figure(figsize=(12, 10))
        
        # Trajectory Plot
        plt.subplot(2, 1, 1)
        plt.plot(self.gt_x, self.gt_y, label='Ground Truth', color='black', linewidth=2)
        plt.plot(self.m1_x, self.m1_y, label='Modo 1 (Odom)', color='red', linestyle='--')
        plt.plot(self.m2_x, self.m2_y, label='Modo 2 (Odom+IMU)', color='orange', linestyle='-.')
        plt.plot(self.m3_x, self.m3_y, label='Modo 3 (+GPS)', color='green', linestyle=':')
        plt.xlabel('X [m]')
        plt.ylabel('Y [m]')
        plt.title('Comparativo de Trajetórias')
        plt.legend()
        plt.grid()
        plt.axis('equal')
        
        # Error Plot
        plt.subplot(2, 1, 2)
        plt.plot(self.times, self.m1_errors, label='Erro Modo 1', color='red')
        plt.plot(self.times, self.m2_errors, label='Erro Modo 2', color='orange')
        plt.plot(self.times, self.m3_errors, label='Erro Modo 3', color='green')
        plt.xlabel('Tempo [s]')
        plt.ylabel('Erro absoluto [m]')
        plt.title('Evolução do Erro de Posição ao longo do tempo')
        plt.legend()
        plt.grid()
        
        plt.tight_layout()
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('localizacao_husky_robotica')
        output_file = os.path.join(pkg_path, 'grafico_comparativo_todos_modos.png')
        plt.savefig(output_file)
        rospy.loginfo(f"Grafico salvo em: {output_file}")

if __name__ == '__main__':
    try:
        node = EvaluateMetricsAll()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
