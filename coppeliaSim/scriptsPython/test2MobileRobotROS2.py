# Este script cria uma interface gráfica simples para controlar um robô móvel Pioneer usando ROS2.
# Ele utiliza o pacote `geometry_msgs` para enviar comandos de velocidade ao robô. 
# A interface gráfica é construída com Tkinter, permitindo que o usuário controle o robô com botões para frente, trás, esquerda, direita e parar.

import rclpy    # Importa o módulo rclpy para interagir com ROS2
from rclpy.node import Node # Importa a classe Node do rclpy para criar um nó ROS2
from geometry_msgs.msg import Twist     # Importa a mensagem Twist para enviar comandos de velocidade ao robô
import tkinter as tk    # Importa o Tkinter para criar a interface gráfica do usuário
import threading    # Importa o módulo threading para executar ROS2 em uma thread separada   

# Define a classe PioneerController que herda de Node
# Esta classe é responsável por publicar comandos de velocidade para o robô Pioneer
# A classe cria um publisher que envia mensagens do tipo Twist para o tópico '/pioneer/cmd_vel'
class PioneerController(Node):
    # Inicializa o nó ROS2 com o nome 'pioneer_controller'
    # Cria um publisher que publica mensagens do tipo Twist no tópico '/pioneer/cmd_vel'
    def __init__(self): # self é o objeto atual da classe, ou seja, a instância do PioneerController, o nó ROS2 que controla o robô
        super().__init__('pioneer_controller') # Inicializa o nó com o nome 'pioneer_controller'
        self.publisher_ = self.create_publisher(Twist, '/pioneer/cmd_vel', 10) # Define o publisher para o tópico '/pioneer/cmd_vel' com uma fila de tamanho 10
    
    # Método para mover o robô com velocidades lineares e angulares especificadas
    # Recebe dois parâmetros: linear (velocidade linear) e angular (velocidade angular)
    # Cria uma mensagem Twist e publica no tópico '/pioneer/cmd_vel'
    def mover(self, linear=0.0, angular=0.0):
        twist = Twist() # Cria uma nova mensagem Twist
        twist.linear.x = linear # Define a velocidade linear no eixo x
        twist.angular.z = angular   # Define a velocidade angular no eixo z
        self.publisher_.publish(twist)  # Publica a mensagem Twist no tópico '/pioneer/cmd_vel'

    # Método para parar o robô, definindo velocidades linear e angular como zero
    def parar(self):
        self.mover(0.0, 0.0) 

# Define a classe RobotGUI que cria a interface gráfica do usuário para controlar o robô
# Esta classe utiliza Tkinter para criar uma janela com botões que enviam comandos ao robô
class RobotGUI:
    # Inicializa a interface gráfica com o controlador do robô
    def __init__(self, controller): 
        self.controller = controller # Armazena a instância do controlador do robô
        self.root = tk.Tk() # Cria a janela principal da interface gráfica
        self.root.title("Controle do Robô") # Define o título da janela

        # Layout em grid para organização
        # Cria botões para controlar o robô com comandos de movimento
        # Botões são organizados em uma grade 3x3
        # Cada botão chama o método mover do controlador com parâmetros específicos para cada direção
        # o botão frente move o robô para frente
        tk.Button(self.root, text="Frente", width=20, command=lambda: self.controller.mover(0.25, 0.0)).grid(row=0, column=1)
        # o botão esquerda move o robô para a esquerda
        tk.Button(self.root, text="Esquerda", width=20, command=lambda: self.controller.mover(0.0, 0.25)).grid(row=1, column=0)
        # o botão parar para o robô
        tk.Button(self.root, text="Parar", width=20, command=self.controller.parar).grid(row=1, column=1)
        # o botão direita move o robô para a direita
        tk.Button(self.root, text="Direita", width=20, command=lambda: self.controller.mover(0.0, -0.25)).grid(row=1, column=2)
        # o botão trás move o robô para trás
        tk.Button(self.root, text="Trás", width=20, command=lambda: self.controller.mover(-0.25, 0.0)).grid(row=2, column=1)

    # Inicia o loop principal da interface gráfica
    def run(self):
        self.root.mainloop() # Inicia o loop principal do Tkinter para exibir a janela e aguardar interações do usuário

# Função principal que inicializa o ROS2, cria o controlador e a interface gráfica
# Executa o ROS2 em uma thread separada para permitir que a interface gráfica funcione
# A função também garante que o nó ROS2 seja destruído e o ROS2 seja desligado corretamente ao final
def main():
    rclpy.init() # Inicializa o ROS2
    controller = PioneerController() # Cria uma instância do controlador do robô

    # Executa o ROS2 em thread separada
    ros_thread = threading.Thread(target=rclpy.spin, args=(controller,), daemon=True) # Cria uma thread para executar o ROS2
    ros_thread.start() # Inicia a thread ROS2

    # Executa a GUI
    gui = RobotGUI(controller) # Cria uma instância da interface gráfica com o controlador do robô
    gui.run() # Inicia o loop principal da interface gráfica

    # Encerramento
    controller.destroy_node()   # Destrói o nó do controlador do robô
    rclpy.shutdown()    # Desliga o ROS2

# Verifica se o script está sendo executado diretamente
if __name__ == '__main__':
    main() # Chama a função principal para iniciar o programa
