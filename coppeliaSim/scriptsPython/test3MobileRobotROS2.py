# Este script implementa um controlador de trajetória para um robô móvel Pioneer usando ROS2.
# Ele recebe a pose do robô e calcula os comandos de velocidade para seguir uma trajetória definida
# com base em pontos de destino. O controlador ajusta a velocidade linear e angular do robô
# para alcançar os pontos de destino, levando em consideração a orientação atual do robô.# O script utiliza o pacote `geometry_msgs` para enviar comandos de velocidade ao robô
## e o pacote `transforms3d` para converter a orientação do robô de quaternion para ângulos de Euler.
# A trajetória é definida por uma série de pontos (XD, YD) que o robô deve seguir.
# O controlador ajusta a velocidade do robô com base na distância e orientação em relação aos pontos de destino.
# O script também inclui um loop que executa até que o robô complete a trajetória ou atinja um tempo máximo definido.
# Ao final, o robô para e uma mensagem é exibida indicando que a trajetória foi concluída.
# Importa os módulos necessários do ROS2 e outras bibliotecas
import rclpy # Importa o módulo rclpy para interagir com ROS2
from rclpy.node import Node # Importa a classe Node do rclpy para criar um nó ROS2
from geometry_msgs.msg import Twist, Pose # Importa as mensagens Twist e Pose do pacote geometry_msgs
from transforms3d.euler import quat2euler # Importa a função quat2euler do pacote transforms3d para converter quaternion em ângulos de Euler
import numpy as np # Importa o NumPy para operações matemáticas e manipulação de arrays
import time # Importa o módulo time para manipulação de tempo

# Define a classe Controller que herda de Node
# Esta classe é responsável por controlar o robô móvel Pioneer, seguindo uma trajetória definida
class Controller(Node): # self é o objeto atual da classe, ou seja, a instância do Controller, o nó ROS2 que controla o robô
    def __init__(self):
        super().__init__('trajectory_controller') # Inicializa o nó ROS2 com o nome 'trajectory_controller'
        self.subscription = self.create_subscription(Pose, '/pioneer/pose', self.pose_callback, 10) # Cria uma assinatura para receber mensagens do tipo Pose no tópico '/pioneer/pose'
        self.publisher = self.create_publisher(Twist, '/pioneer/cmd_vel', 10) # Cria um publisher que publica mensagens do tipo Twist no tópico '/pioneer/cmd_vel'

        self.cmd_msg = Twist() # Cria uma nova mensagem Twist para enviar comandos de velocidade ao robô
        self.x = 0.0 # Inicializa a posição x do robô
        self.y = 0.0    # Inicializa a posição y do robô
        self.psi = 0.0  # Inicializa a orientação do robô (ângulo psi)

        # Trajetória desejada
        self.XD = [1.5, 1.5, -1.5, -1.5, 0.0]   # Lista de coordenadas x dos pontos de destino
        self.YD = [1.0, -1.0, -1.0, 1.0, 0.0]   # Lista de coordenadas y dos pontos de destino
        self.C = 0 # Contador para o ponto atual da trajetória
        self.ku = 0.5   # Ganho para a velocidade linear
        self.kw = 0.3   # Ganho para a velocidade angular
        self.ko = 0.1   # Ganho para a orientação   

    # Callback para receber a pose do robô
    def pose_callback(self, msg):
        self.x = msg.position.x # Atualiza a posição x do robô com os dados recebidos
        self.y = msg.position.y # Atualiza a posição y do robô com os dados recebidos

        # Converte a orientação do robô de quaternion para ângulos de Euler
        qx = msg.orientation.x  # Extrai os componentes do quaternion da mensagem recebida
        qy = msg.orientation.y  # Extrai os componentes do quaternion da mensagem recebida
        qz = msg.orientation.z  # Extrai os componentes do quaternion da mensagem recebida
        qw = msg.orientation.w  # Extrai os componentes do quaternion da mensagem recebida

        roll, pitch, yaw = quat2euler([qw, qx, qy, qz], axes='sxyz') # Converte o quaternion para ângulos de Euler (roll, pitch, yaw)
        self.psi = yaw # Atualiza a orientação do robô com o ângulo yaw (psi)

    # Método principal que executa o controlador
    # Este método é responsável por calcular os comandos de velocidade do robô para seguir a trajetória
    # Ele utiliza um loop para atualizar a posição do robô e enviar comandos de velocidade até que a trajetória seja concluída ou um tempo máximo seja atingido
    def run(self):
        start_time = time.time()    # Armazena o tempo de início da execução
        last_control_time = time.time() # Armazena o último tempo de controle
        tmax = 300  # Define o tempo máximo de execução em segundos (300 segundos = 5 minutos)

        # Inicia o loop principal do controlador
        # O loop continua enquanto o ROS2 estiver ativo e o tempo máximo não for atingido
        while rclpy.ok() and (time.time() - start_time) < tmax:
            rclpy.spin_once(self) # Processa uma vez o ROS2 para receber mensagens e executar callbacks

            if self.C >= len(self.XD): # Verifica se todos os pontos da trajetória foram alcançados
                break

            if time.time() - last_control_time > 0.01:  # Verifica se já se passaram 10 milissegundos desde o último controle
                last_control_time = time.time() # Atualiza o tempo do último controle

                Pd = np.array([self.XD[self.C], self.YD[self.C]])   # Obtém o ponto de destino atual da trajetória
                Xtil = Pd - np.array([self.x, self.y])  # Calcula o vetor de erro entre o ponto de destino e a posição atual do robô
                rho = np.linalg.norm(Xtil) # Calcula a distância entre o robô e o ponto de destino

                # Verifica se a distância é menor que um pequeno valor (0.5) para considerar que o robô alcançou o ponto de destino
                if rho < 0.5:
                    self.C += 1 # Incrementa o contador para o próximo ponto da trajetória
                    continue # Continua para o próximo loop

                # Calcula o ângulo do robô atual em relação ao vetor de erro e o erro de orientação
                theta = np.arctan2(Xtil[1], Xtil[0]) # Calcula o ângulo entre o vetor de erro e o eixo x
                alfa = theta - self.psi # Calcula o erro de orientação (alfa) entre o ângulo do robô e o ângulo do vetor de erro
                alfa = (alfa + np.pi) % (2 * np.pi) - np.pi # Normaliza o ângulo alfa para o intervalo [-pi, pi]
                theta = (theta + np.pi) % (2 * np.pi) - np.pi # Normaliza o ângulo theta para o intervalo [-pi, pi]

                u = self.ku * np.cos(alfa) * np.tanh(rho)   # Calcula a velocidade linear do robô com base no erro de orientação e na distância ao ponto de destino
                w = (u * np.sin(alfa) / rho) + self.kw * alfa + self.ko * (theta ** 2) * alfa # Calcula a velocidade angular do robô com base na velocidade linear, no erro de orientação e no ângulo do vetor de erro

                self.cmd_msg.linear.x = float(u) # Define a velocidade linear do robô na mensagem Twist
                self.cmd_msg.angular.z = float(w)   # Define a velocidade angular do robô na mensagem Twist
                self.publisher.publish(self.cmd_msg) # Publica a mensagem Twist no tópico '/pioneer/cmd_vel'

                # Imprime as informações de estado do robô
                print(f"x: {self.x:.2f}, y: {self.y:.2f}, psi: {self.psi:.2f}, alvo: ({Pd[0]}, {Pd[1]})")

        self.cmd_msg.linear.x = 0.0 # Define a velocidade linear como zero para parar o robô
        self.cmd_msg.angular.z = 0.0 # Define a velocidade angular como zero para parar o robô
        self.publisher.publish(self.cmd_msg)    # Publica a mensagem Twist com velocidades zero para parar o robô
        print("Trajetória finalizada.") # Imprime uma mensagem indicando que a trajetória foi concluída

def main(args=None):
    rclpy.init(args=args) # Inicializa o ROS2
    controller = Controller()    # Cria uma instância do controlador
    controller.run()    
    controller.destroy_node()
    rclpy.shutdown() # Encerra o ROS2

if __name__ == '__main__':
    main()
