import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from transforms3d.euler import quat2euler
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
        self.points = [
                [    0,    0,np.deg2rad(  0),'l'],
                [    0,    0,np.deg2rad(  0),'l'],
                [    0,    0,np.deg2rad( 90),'a'],
                [    0,1.505,np.deg2rad( 90),'l'],
                [    0,1.505,np.deg2rad(175),'a'],
                [    0,1.505,np.deg2rad( 90),'a'],
                [    0, 2.52 ,np.deg2rad( 90),'l'],
                [    0, 2.52 ,np.deg2rad(  0),'a'],
                [1.535, 2.52 ,np.deg2rad(  0),'l'],
                [1.535, 2.52 ,np.deg2rad(-90),'a'],
                [1.535, 2.52 ,np.deg2rad(  0),'a'],
                [2.550, 2.52 ,np.deg2rad(  0),'l'],
                [2.550, 2.52 ,np.deg2rad(-90),'a'],
                [2.550,-2.52 ,np.deg2rad(-90),'l'],
                [2.550,-2.52 ,np.deg2rad(-175),'a'],
                [1.535,-2.52 ,np.deg2rad(-175),'l'],
                [1.535,-2.52 ,np.deg2rad( 90),'a'],
                [1.535,-2.52 ,np.deg2rad(-175),'a'],
                [-2.420,-2.52 ,np.deg2rad(-175),'l'],
                [-2.420,-2.52 ,np.deg2rad(90),'a'],
                [-2.420,-1.51 ,np.deg2rad(90),'l'],
                [-2.420,-1.51 ,np.deg2rad(0),'a'],
                [-2.420,-1.51 ,np.deg2rad(90),'a'],
                [-2.420,    0 ,np.deg2rad(90),'l'],
                [-2.420,    0 ,np.deg2rad(0),'a'],
                [     0,    0 ,np.deg2rad(0),'l'],
                ]

        self.counter = 0  # índice começa em 0
        self.ku = 0.75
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

        # Converte o quaternion para ângulos de Euler
        roll, pitch, yaw = quat2euler([qw, qx, qy, qz], axes='sxyz')
        self.psi = yaw  # ângulo de orientação

    def run(self):
        start_time = time.time()
        last_control_time = time.time()
        tmax = 300  # tempo máximo de execução

        Pd = np.array([
            self.points[self.counter][0], 
            self.points[self.counter][1], 
            self.points[self.counter][2]
            ])
        self.counter += 1

        while rclpy.ok() and (time.time() - start_time) < tmax:
            rclpy.spin_once(self)

            #if self.C >= len(self.XD):
                #break  # Trajetória concluída

            # Controle a cada 0.1s
            if time.time() - last_control_time > 0.1:
                last_control_time = time.time()

                Xtil = Pd - np.array([self.x, self.y, self.psi])
                rho = np.abs(Xtil)

                if (rho[0] < 0.3) and (rho[1] < 0.3) and (rho[2] < np.deg2rad(10)):
                    # Chegou no ponto
                    if self.counter == len(self.points):
                        break
                    print(f">>>>>>>>>>> NOVO PONTO {self.counter} {self.points[self.counter]} <<<<<<<<<")
                    Pd = np.array([
                        self.points[self.counter][0], 
                        self.points[self.counter][1], 
                        self.points[self.counter][2]
                        ])
                    self.counter += 1

                # Ud = np.array([0,0])

                if self.points[self.counter-1][-1] == 'l':
            
                    A = np.array([[np.cos(self.psi), 0],
                                [np.sin(self.psi),  0]])
                    
                    Kd = np.diag([1.0, 1.0])
                    Xtil = Pd - np.array([self.x, self.y, self.psi])
                    Ud = np.linalg.pinv(A) @ (Kd @ Xtil[[0, 1]])

                elif self.points[self.counter-1][-1] == 'a':
                    Xtil = Pd - np.array([self.x, self.y, self.psi])
                    Ud =  Xtil[2] * np.array([0,0.75])

                # Publica velocidade
                self.cmd_msg.linear.x = float(Ud[0])
                self.cmd_msg.angular.z = float(Ud[1])
                self.publisher.publish(self.cmd_msg)

                # print(f"x: {self.x:.2f}, y: {self.y:.2f}, psi: {self.psi:.2f}, alvo: ({Pd[0]}, {Pd[1]})")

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
