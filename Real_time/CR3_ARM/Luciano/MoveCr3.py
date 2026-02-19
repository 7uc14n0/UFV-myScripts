#Este scrip é um código para mover o robô dobot CR3 de uma pose inicial para um pose específica.
#Ele utiliza ROS2 para se comunicar com o robô receber a pose do robô e enviar comandos de movimento.
#O código define uma função move_cr3 que recebe como parâmetros as coordenadas x, y, z
#e os ângulos de rotação rx, ry, rz. A função envia o comando de movimento
#para o robô.
#No final do código, a função move_cr3 é chamada com valores específicos para mover o robô para a pose desejada.

# Inclusão de3 bibliotecas
import time # Importa a biblioteca time para adicionar delays
import rclpy # Importa a biblioteca rospy para criar nós ROS
from rclpy.node import Node # Importa a classe Node para criar nós ROS
from dobot_msgs_v3.srv import GetPose # Importa o serviço SetPTPWithLCmd para enviar comandos de movimento ao robô
from dobot_msgs_v3.srv import MovJ

# Definição da classe Controller_CR3 e nó ROS
class Controller_CR3(Node):
    def __init__(self):
        super().__init__('Controller_CR3') # Inicializa a classe base Node com o nome 'Controller_CR3'
        # Cria um client 'GetPose' para receber a pose atual do robô
        self.client_pose = self.create_client(GetPose, '/dobot_bringup_v3/srv/GetPose')
        
        # Espera até que o serviço 'GetPose' esteja disponível
        while not self.client_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço GetPose não disponível, esperando...')
            
        # Cria m client 'MovJ' para enviar comandos de movimento ao robô
        self.client_move = self.create_client(MovJ, '/dobot_bringup_v3/srv/MovJ')
        # Espera até que o serviço 'MovJ' esteja disponível
        while not self.client_move.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço MovJ não disponível, esperando...')
        
    # Função para receber a pose atual do robô    
    def getPose(self):
        # Cria uma requisição para o serviço 'GetPose' 
        req = GetPose.Request()  
        
        # Envia a requisição e espera pela resposta
        future = self.client_pose.call_async(req) # Envia a requisição de forma assíncrona
        rclpy.spin_until_future_complete(self, future) # Aguarda até que a resposta seja recebida
        resp = future.result() # Obtém a resposta do serviço
        pose_str = getattr(resp, 'pose', None)  # Obtém a pose do robô como string a partir da resposta
        if pose_str is not None:
            # Remove as chaves {} e divide a string pelos valores
            pose_values = pose_str.strip('{}').split(',')
            # Converte strings para float
            pose_x = float(pose_values[0])
            pose_y = float(pose_values[1])
            pose_z = float(pose_values[2])
            pose_rx = float(pose_values[3])
            pose_ry = float(pose_values[4])
            pose_rz = float(pose_values[5])
            # Exibe a pose atual do robô
            self.get_logger().info('Pose atual do robô: x=%f, y=%f, z=%f, rx=%f, ry=%f, rz=%f' %
                              (pose_x, pose_y, pose_z, pose_rx, pose_ry, pose_rz))
        else:
            self.get_logger().error('Falha ao obter pose do robô')
            
        time.sleep(2) # Adiciona um delay de 2 segundos para garantir que a mensagem seja processada
        
    # Função colocar o robô na posição inicial
    def inicialPose(self):       
        # Envia o comando de movimento para o robô através do serviço 'MovJ'
        movj  = MovJ.Request()  # Cria uma requisição para o serviço 'MovJ'
        movj.x = -0.073400
        movj.y = -233.645493
        movj.z = 754.664795
        movj.rx = -90.003403
        movj.ry = 0.000000
        movj.rz = 179.944305
        self.client_move.call_async(movj) # Envia o comando de movimento de forma assíncrona
        
        time.sleep(2) # Adiciona um delay de 2 segundos para garantir que

    # Função para mover o robô para a pose desejada
    def move_cr3(self, dPose):
        # Envia o comando de movimento para o robô
        movj  = MovJ.Request()
        movj.x = dPose[0]
        movj.y = dPose[1]
        movj.z = dPose[2]
        movj.rx = dPose[3]
        movj.ry = dPose[4]
        movj.rz = dPose[5]
        self.client_move.call_async(movj) # Envia o comando de movimento de forma assíncrona
        
        time.sleep(2) # Adiciona um delay de 2 segundos para garantir que o movimento seja concluído


def main(args=None):
    # Inicializa e ativa o nó ROS
    rclpy.init(args=args) # Inicializa o nó ROS com o nome 'Controller_CR3'
    Controller_Node = Controller_CR3() # Cria uma instância da classe Controller_CR3
    
    # Coloca o robô na posição inicial
    Controller_Node.inicialPose() # Chama a função inicialPose para mover o robô para a pose inicial
    # Aguardar que o robô atinja a pose inicial e pressione enter
    #input("Pressione Enter quando o robô atingir a pose inicial...")
    
    #Lê a pose atual do robô
    Controller_Node.getPose() # Chama a função getPose para ler a pose atual do robô
    
    # Move o robô para a pose desejada
    dPose = [340.693,-230.756,438.621,-58.193,-89.179,148.631] # Define a pose desejada com coordenadas x, y, z e ângulos rx, ry, rz
    Controller_Node.move_cr3(dPose) # Chama a função move_cr3 para mover o robô
    #Lê a pose atual do robô
    Controller_Node.getPose() # Chama a função getPose para ler a pose atual do robô    
    
    # Encerra a conexão com o robô e o nó ROS
    Controller_Node.destroy_node() # Destroi o nó ROS
    rclpy.shutdown() # Encerra o nó ROS com a mensagem "Fim do programa"
    
if __name__ == '__main__':
    main()
