import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from math import atan2, asin
import numpy as np
import time

class Controller(Node):
    def __init__(self):
        super().__init__('trajectory_controller')
        self.subscription = self.create_subscription(Odometry, '/pose', self.odom_callback, 20)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 20)

        self.cmd_msg = Twist()
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0

        # Trajetória desejada
        self.XD = [2.5, 2.5, -2.5, -2.5]
        self.YD = [1.5, -1.5, -1.5, 1.5]
        self.C = 0  # índice começa em 0
        self.ku = 0.5
        self.kw = 0.5
        self.ko = 0.1

    def odom_callback(self, msg):
        # Atualiza posição e orientação
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # Converte o quaternion para ângulo de Euler (yaw)
        # Implementação direta para yaw (2D)
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = atan2(siny_cosp, cosy_cosp)
        self.psi = yaw  # ângulo de orientação

    def run(self):
        start_time = time.time()
        last_control_time = time.time()
        tmax = 300  # tempo máximo de execução

        while rclpy.ok() and (time.time() - start_time) < tmax:
            rclpy.spin_once(self)

            if self.C >= len(self.XD):
                break  # Trajetória concluída

            # Controle a cada 0.1s
            if time.time() - last_control_time > 0.01:
                last_control_time = time.time()

                Pd = np.array([self.XD[self.C], self.YD[self.C]])
                Xtil = Pd - np.array([self.x, self.y])
                rho = np.linalg.norm(Xtil)

                if rho < 0.5:
                    # Chegou no ponto
                    self.C += 1
                    continue

                theta = np.arctan2(Xtil[1], Xtil[0])
                alfa = theta - self.psi

                # Normaliza os ângulos para [-pi, pi]
                alfa = (alfa + np.pi) % (2 * np.pi) - np.pi
                theta = (theta + np.pi) % (2 * np.pi) - np.pi

                u = self.ku * np.cos(alfa) * np.tanh(rho)
                w = (u * np.sin(alfa) / rho) + self.kw * alfa + self.ko * (theta ** 2) * alfa

                # Publica velocidade
                self.cmd_msg.linear.x = float(u)
                self.cmd_msg.angular.z = float(w)
                self.publisher.publish(self.cmd_msg)

                print(f"x: {self.x:.2f}, y: {self.y:.2f}, psi: {self.psi:.2f}, alvo: ({Pd[0]}, {Pd[1]})")

        # Para o robô ao final
        self.cmd_msg.linear.x = 0.0
        self.cmd_msg.angular.z = 0.0
        self.publisher.publish(self.cmd_msg)
        print("Trajetória finalizada.")

def main(args=None):
    rclpy.init(args=args)
    controller = Controller()
    controller.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
