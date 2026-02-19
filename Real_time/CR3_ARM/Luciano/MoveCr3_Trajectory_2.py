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
from dobot_msgs_v3.srv import JointMovJ

# Matriz com 5 poses: primeira é a dPose fornecida, as demais preenchidas com zeros
dPoses = [
       [11.8951,
            -55.3673,
            -2.353,
            -28.007,
            93.3683,
            -0.0302],
    #    [103.912003, -462.343994, 170.066101, 89.838997, -53.919701, -47.391800],
    #    [393.421814, -258.138885, 162.382004, 89.864502, -52.485199, -3.119800],
    #    [449.289490, 139.862793, 162.397705, 89.862000, -52.488899, 47.444599],
    #    [301.522797, -264.132996, 460.312012, -87.334297, -80.168098, 171.714706],
]
count = 0 # Índice para acessar as poses na matriz dPoses

# Definição da classe Controller_CR3 e nó ROS
class Controller_CR3(Node):
    def __init__(self):
        super().__init__('Controller_CR3') # Inicializa a classe base Node com o nome 'Controller_CR3'
        # Cria um client 'GetPose' para receber a pose atual do robô
        self.client_pose = self.create_client(GetPose, '/dobot_bringup_v3/srv/GetPose')
        
        # Espera até que o serviço 'GetPose' esteja disponível
        while not self.client_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço GetPose não disponível, esperando...')
            
        # Cria m client 'JointMovJ' para enviar comandos de movimento ao robô
        self.client_move = self.create_client(JointMovJ, '/dobot_bringup_v3/srv/JointMovJ')
        # Espera até que o serviço 'JointMovJ' esteja disponível
        while not self.client_move.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço JointMovJ não disponível, esperando...')
        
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
           
        else:
            self.get_logger().error('Falha ao obter pose do robô')
            
        return [pose_x, pose_y, pose_z, pose_rx, pose_ry, pose_rz] # Retorna a pose como uma lista de valores float
        
    # Função colocar o robô na posição inicial
    def inicialPose(self):       
        # Envia o comando de movimento para o robô através do serviço 'MovJ'
        jmovj  = JointMovJ.Request()  # Cria uma requisição para o serviço 'MovJ'
        jmovj.j1 = 0.0
        jmovj.j2 = 0.0
        jmovj.j3 = 0.0
        jmovj.j4 = 0.0
        jmovj.j5 = 0.0
        jmovj.j6 = 0.0
        self.client_move.call_async(jmovj) # Envia o comando de movimento de forma assíncrona
        
        time.sleep(2) # Adiciona um delay de 2 segundos para garantir que

    # Função para mover o robô para a pose desejada
    def move_cr3(self, dPose):
        # Envia o comando de movimento para o robô
        jmovj  = JointMovJ.Request()
        jmovj.j1 = dPose[0]
        jmovj.j2 = dPose[1]
        jmovj.j3 = dPose[2]
        jmovj.j4 = dPose[3]
        jmovj.j5 = dPose[4]
        jmovj.j6 = dPose[5]
        self.client_move.call_async(jmovj) # Envia o comando de movimento de forma assíncrona
        
        #time.sleep(2) # Adiciona um delay de 2 segundos para garantir que o movimento seja concluído

    def poseCheck(self, current_pose, target_pose, tol_trans=3.0, tol_rot=3.0):
        def ang_diff(angle1, angle2):
            # Calculate the difference between two angles
            diff = angle1 - angle2
            return (diff + 180) % 360 - 180
        # checar translação
        if (abs(current_pose[0]-target_pose[0]) <= tol_trans and
               abs(current_pose[1]-target_pose[1]) <= tol_trans and
               abs(current_pose[2]-target_pose[2]) <= tol_trans and
               ang_diff(current_pose[3], target_pose[3]) <= tol_rot and
               ang_diff(current_pose[4], target_pose[4]) <= tol_rot and
               ang_diff(current_pose[5], target_pose[5]) <= tol_rot):
               #self.get_logger().info('Pose alvo alcançada.')
               return True
        else:
            return False

def main(args=None):
    global count, dPoses
    # Inicializa e ativa o nó ROS
    rclpy.init(args=args) # Inicializa o nó ROS com o nome 'Controller_CR3'
    Controller_Node = Controller_CR3() # Cria uma instância da classe Controller_CR3
    
    # Coloca o robô na posição inicial
    Controller_Node.inicialPose() # Chama a função inicialPose para mover o robô para a pose inicial
    # Aguardar que o robô atinja a pose inicial e pressione enter
    input("Pressione Enter quando o robô atingir a pose inicial...")
    
    #Move o robô em trajectória planejada
    endTrajectory = False
    while not endTrajectory:
        # Move o robô para a pose desejada
        Controller_Node.move_cr3(dPoses[count]) # Chama a função move_cr3 para mover o robô
        #Lê a pose atual do robô
        currentPose= Controller_Node.getPose() # Chama a função getPose para ler a pose atual do robô    
        # Verifica se o robô atingiu a pose desejada
        endTrajectory = Controller_Node.poseCheck(currentPose, dPoses[count])
        if endTrajectory:
            Controller_Node.get_logger().info(f'Pose {count+1} alcançada.')
            count += 1
            if count >= len(dPoses):
                endTrajectory = True
            else:
                endTrajectory = False
        else:
            time.sleep(1) # Aguarda 1 segundo antes de verificar novamente
        
    # Encerra a conexão com o robô e o nó ROS
    Controller_Node.destroy_node() # Destroi o nó ROS
    rclpy.shutdown() # Encerra o nó ROS com a mensagem "Fim do programa"
    
if __name__ == '__main__':
    main()
