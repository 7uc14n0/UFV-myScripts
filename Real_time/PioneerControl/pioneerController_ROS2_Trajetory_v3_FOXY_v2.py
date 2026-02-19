import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from transforms3d.euler import quat2euler  # substitui tf_transformations
from std_msgs.msg import String
import numpy as np
import time

class Controller(Node):
    def __init__(self):
        super().__init__('trajectory_controller')
        self.msgReceiver = self.create_subscription(String, '/string', self.start_callback, 10)
        self.subscription = self.create_subscription(Odometry, '/pose', self.odom_callback, 20)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 20)

        self.started = False
        self.cmd_msg = Twist()
        self.x = 0.0
        self.y = 0.0
        self.psi = 0.0

        # Trajetória desejada
        self.XD = [0.75, 0.75, -0.75, -0.75]
        self.YD = [1.0, -1.0, -1.0, 1.0]
        self.C = 0  # índice começa em 0
        self.ku = 0.5
        self.kw = 0.5
        self.ko = 0.1    
    
    # aguarda mensagem se mensagem igual a star segue o restante do programa se não aguarda
    def start_callback(self, msg):
        if msg.data == "start":
            self.get_logger().info("Recebido comando START!")
            self.started = True
        else:
            self.get_logger().info("Recebido comando STOP!")
            self.started = False

    def odom_callback(self, msg):
        # Atualiza posição e orientação
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # Converte o quaternion para ângulos de Euler
        # quat2euler usa ordem (w, x, y, z)
        roll, pitch, yaw = quat2euler([qw, qx, qy, qz])
        self.psi = yaw  # ângulo de orientação

    def run(self):
        start_time = time.time()
        last_control_time = time.time()
        tmax = 300  # tempo máximo de execução
        
        # Aguarda comando start
        self.get_logger().info("Aguardando comando START no tópico /string...")
        while rclpy.ok() and not self.started:
            rclpy.spin_once(self, timeout_sec=0.1)

        while rclpy.ok() and (time.time() - start_time) < tmax and self.started:
            print("Iniciando controle de trajetória...")
            rclpy.spin_once(self)

            if self.C >= len(self.XD):
                break  # Trajetória concluída

            # Controle a cada 0.01s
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
    rclpy.init(args=args) #inicializa o ROS2
    controller = Controller() #cria o nó
    controller.run()    #executa o controle
    controller.destroy_node()   #destroi o nó
    rclpy.shutdown()    #finaliza o ROS2

if __name__ == '__main__':
    main()

