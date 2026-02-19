import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
import math
import random
import time

class PioneerController(Node):
    def __init__(self):
        super().__init__('pioneer_logic_controller')
        
        qos_cmd = QoSProfile(depth=10)
        qos_cmd.reliability = ReliabilityPolicy.BEST_EFFORT   # ou RELIABLE, teste qual o driver espera
        qos_cmd.history = HistoryPolicy.KEEP_LAST  
        # publisher (use consistent name self.cmd_pub)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 20)
        
        qos_odom = QoSProfile(depth=10)
        qos_odom.reliability = ReliabilityPolicy.RELIABLE
        
        # subscription to nav_msgs/Odometry (real robot publishes on /odom)
        self.subscription = self.create_subscription(Odometry, '/pose', self.pose_callback, 20)

        # subscription to start/stop commands
        self.msgReceiver = self.create_subscription(String, '/string', self.start_callback, 10)
        self.started = False

        # contador de eventos start para garantir processamento único por mensagem
        self.start_seq = 0
        self.start_seq_processed = 0
        self.volume_requested = False

        # publisher de solicitação de medir volume (se necessário)
        self.volume_request_pub = self.create_publisher(String, '/volume_request', 10)  

        # Pontos de Interesse
        self.points = {
            'A': {'x': +1.10, 'y': +1.0},
            'B': {'x': +1.10, 'y': -1.10},
            'C': {'x': -1.10, 'y': -1.0},
            'D': {'x': -1.10, 'y': +1.0},
            'X': {'x': +3.0, 'y': 0.000} # Ponto Central
        }

        self.remaining_points = ['A', 'B', 'C', 'D']

        # Estado do Robô
        self.current_pose = None
        self.current_yaw = 0.0
        self.target_point = None
        self.state = 'IDLE' # Estados: IDLE, PICKING, RETURNING, WAITING, FINISHED
        
        # Controle de Ciclos
        self.cycles_completed = 0
        self.max_cycles = 5
        self.wait_time = 1.0 # Segundos
        self.wait_start_time = 0

        # Ganhos do Controlador Proporcional
        self.kp_linear = 0.4
        self.kp_angular = 0.5
        self.tolerance_dist = 0.1 # Tolerância para chegar ao ponto (metros)

        # Timer de Controle (Loop principal da lógica - 10Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Controlador Iniciado. Aguardando Pose do Lua...")

    # aguarda mensagem se mensagem igual a star segue o restante do programa se não aguarda
    def start_callback(self, msg):
        if msg.data == "start":
            self.start_seq += 1
            self.get_logger().info(f"Recebido comando START! seq={self.start_seq}")
            self.started = True
        else:
            self.get_logger().info("Recebido comando STOP!")
            self.started = False

    def pose_callback(self, msg):
        """ Atualiza a pose global e converte Quaternion para Euler (Yaw) """
        # msg is nav_msgs/Odometry: pose is in msg.pose.pose
        # store Pose() (geometry_msgs.msg.Pose) to self.current_pose for easy access
        self.current_pose = msg.pose.pose

        # Conversão simples de Quaternion para Yaw (rotação eixo Z)
        q = self.current_pose.orientation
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
            if abs(angle_error) > 0.2:
                twist.linear.x = 0.0
                twist.angular.z = self.kp_angular * angle_error
            else:
                # Movimento suave (linear + angular)
                twist.linear.x = min(self.kp_linear * dist, 0.5) # Limita vel máx a 0.5
                twist.angular.z = self.kp_angular * angle_error
        else:
            # Chegou
            return True 

        # publica comando de velocidade enquanto não chegou
        self.cmd_pub.publish(twist)
        return False

    def control_loop(self):
        """ Máquina de Estados Principal """
        if self.current_pose is None:
            return

        if self.state == 'IDLE':
            if len(self.remaining_points) == 0:
                self.state = 'FINISHED'
                self.get_logger().info("Todas as caixas foram visitadas! Missão concluída.")
                return

            key = random.choice(self.remaining_points)
            self.remaining_points.remove(key)

            self.target_point = self.points[key]
            self.state = 'PICKING'
            self.get_logger().info(f"Indo buscar caixa {key} (restam: {self.remaining_points})")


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
                        
             # Envia APENAS UMA vez a solicitação de medição
            if (self.start_seq == self.start_seq_processed) and (not self.volume_requested):
                volume_msg = String()
                volume_msg.data = "measure"
                self.volume_request_pub.publish(volume_msg)
                self.volume_requested = True  # <- GARANTE que não envia de novo
                self.get_logger().info("Solicitação de medição de volume enviada.")

            # Logs
            self.get_logger().info("Aguardando comando START no tópico /string...")
            self.get_logger().info(f"start_seq={self.start_seq}, processed={self.start_seq_processed}, started={self.started}") 

            # Processa somente uma vez cada comando start
            if ((rclpy.ok() and self.started) and (self.start_seq > self.start_seq_processed)):
                self.start_seq_processed = self.start_seq
                self.cycles_completed += 1
                self.state = 'IDLE'
                self.started = False

                # Reseta para próxima vez que entrar em WAITING
                self.volume_requested = False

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
