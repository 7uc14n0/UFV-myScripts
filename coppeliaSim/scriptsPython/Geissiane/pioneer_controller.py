import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Twist
import math
import random
import time

class PioneerController(Node):
    def __init__(self):
        super().__init__('pioneer_logic_controller')

        # --- Configurações ---
        self.pose_sub = self.create_subscription(Pose, '/pioneer/pose', self.pose_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/pioneer/cmd_vel', 10)
        
        # Pontos de Interesse
        self.points = {
            'A': {'x': -1.250, 'y': +1.250},
            'B': {'x': +0.250, 'y': +1.250},
            'C': {'x': -1.250, 'y': -1.250},
            'D': {'x': +0.250, 'y': -1.250},
            'X': {'x': +0.775, 'y': 0.000} # Ponto Central
        }

        # Estado do Robô
        self.current_pose = None
        self.current_yaw = 0.0
        self.target_point = None
        self.state = 'IDLE' # Estados: IDLE, PICKING, RETURNING, WAITING, FINISHED
        
        # Controle de Ciclos
        self.cycles_completed = 0
        self.max_cycles = 5
        self.wait_time = 5.0 # Segundos
        self.wait_start_time = 0

        # Ganhos do Controlador Proporcional
        self.kp_linear = 0.5
        self.kp_angular = 2.0
        self.tolerance_dist = 0.1 # Tolerância para chegar ao ponto (metros)

        # Timer de Controle (Loop principal da lógica - 10Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Controlador Iniciado. Aguardando Pose do Lua...")

    def pose_callback(self, msg):
        """ Atualiza a pose global e converte Quaternion para Euler (Yaw) """
        self.current_pose = msg
        
        # Conversão simples de Quaternion para Yaw (rotação eixo Z)
        q = msg.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def get_distance(self, target):
        """ Distância Euclidiana atual até o alvo """
        if not self.current_pose: return 0.0
        dx = target['x'] - self.current_pose.position.x
        dy = target['y'] - self.current_pose.position.y
        return math.sqrt(dx**2 + dy**2)

    def get_angle_to_target(self, target):
        """ Ângulo desejado para o alvo """
        if not self.current_pose: return 0.0
        dx = target['x'] - self.current_pose.position.x
        dy = target['y'] - self.current_pose.position.y
        return math.atan2(dy, dx)

    def stop_robot(self):
        twist = Twist()
        self.cmd_pub.publish(twist)

    def move_to_target(self, target):
        """ Lógica de Controle Proporcional """
        dist = self.get_distance(target)
        target_angle = self.get_angle_to_target(target)
        
        # Erro angular (normalizado entre -pi e pi)
        angle_error = target_angle - self.current_yaw
        angle_error = (angle_error + math.pi) % (2 * math.pi) - math.pi

        twist = Twist()

        if dist > self.tolerance_dist:
            # Se o erro angular for muito grande, gira no próprio eixo primeiro
            if abs(angle_error) > 0.5:
                twist.linear.x = 0.0
                twist.angular.z = self.kp_angular * angle_error
            else:
                # Movimento suave (linear + angular)
                twist.linear.x = min(self.kp_linear * dist, 0.5) # Limita vel máx a 0.5
                twist.angular.z = self.kp_angular * angle_error
        else:
            # Chegou
            return True 

        self.cmd_pub.publish(twist)
        return False

    def control_loop(self):
        """ Máquina de Estados Principal """
        if self.current_pose is None:
            return

        if self.state == 'IDLE':
            # Inicia um novo ciclo se não acabou
            if self.cycles_completed < self.max_cycles:
                key = random.choice(['A', 'B', 'C', 'D'])
                self.target_point = self.points[key]
                self.state = 'PICKING'
                self.get_logger().info(f"Ciclo {self.cycles_completed + 1}/{self.max_cycles}: Indo buscar em {key}...")
            else:
                self.state = 'FINISHED'
                self.get_logger().info("Missão Cumprida! 5 Ciclos finalizados.")

        elif self.state == 'PICKING':
            # Vai até o ponto sorteado
            if self.move_to_target(self.target_point):
                self.stop_robot()
                self.target_point = self.points['X']
                self.state = 'RETURNING'
                self.get_logger().info("Caixa pega. Voltando para o Centro (X)...")

        elif self.state == 'RETURNING':
            # Vai até o centro X
            if self.move_to_target(self.target_point):
                self.stop_robot()
                self.state = 'WAITING'
                self.wait_start_time = time.time()
                self.get_logger().info(f"No centro. Aguardando {self.wait_time}s...")

        elif self.state == 'WAITING':
            # Espera o tempo configurado
            if (time.time() - self.wait_start_time) > self.wait_time:
                self.cycles_completed += 1
                self.state = 'IDLE'

        elif self.state == 'FINISHED':
            self.stop_robot()
            # Opcional: self.destroy_node()

def main(args=None):
    rclpy.init(args=args)
    controller = PioneerController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.stop_robot()
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
