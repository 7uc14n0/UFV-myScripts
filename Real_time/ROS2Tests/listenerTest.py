# Este scritpt é um código para testar um listener ROS2 que recebe mensagens de um tópico específico.
# Ele utiliza ROS2 para se comunicar e receber mensagens do tipo string e float
# O código define uma classe ListenerTest que cria um nó ROS2 e assina um tópico para receber mensagens.
# No final do código, o nó é inicializado e executado para ouvir as mensagens.
import rclpy  # Importa a biblioteca rclpy para criar nós ROS2
from rclpy.node import Node  # Importa a classe Node para criar nós ROS2
from std_msgs.msg import String  # Importa a mensagem String do pacote std_msgs
from std_msgs.msg import Float32  # Importa a mensagem Float32 do pacote std_msgs
from std_msgs.msg import Float32MultiArray  # Importa a mensagem Float32 do pacote std_msgs
class ListenerTest(Node):
    def __init__(self):
        super().__init__('listener_test')  # Inicializa a classe base Node com o nome 'listener_test'
        # Cria uma assinatura para o tópico '/test_topic' com a mensagem String
        self.subscription = self.create_subscription(
            String,
            '/test_topic',
            self.listener_callback,
            10)
        self.subscription  # Evita aviso de variável não utilizada
        # Cria uma assinatura para o tópico '/float_topic' com a mensagem Float32
        self.float_subscription = self.create_subscription(
            Float32,
            '/float_topic',
            self.float_listener_callback,
            10)
        self.float_subscription  # Evita aviso de variável não utilizada
        
        self.subscription_pose = self.create_subscription(
            Float32MultiArray, 'pose_topic', self.pose_callback, 10
        )
        self.subscription_pose  # Evita aviso de variável não utilizada

    # Função de callback que é chamada quando uma mensagem é recebida
    def listener_callback(self, msg):
        self.get_logger().info(f'Recebido: {msg.data}')  # Loga a mensagem recebida
        
    # Função de callback que é chamada quando uma mensagem Float32 é recebida
    def float_listener_callback(self, msg):
        self.get_logger().info(f'Recebido Float: {msg.data}')  # Loga a mensagem Float32 recebida
     
    # Função de callback que é chamada quando uma mensagem Float32MultiArray é recebida    
    def pose_callback(self, msg):
        self.get_logger().info(f'Recebido Pose: {msg.data}')  # Loga a mensagem Float32MultiArray recebida
        
def main(args=None):
    rclpy.init(args=args)  # Inicializa o sistema ROS2
    listener_test = ListenerTest()  # Cria uma instância do ListenerTest
    rclpy.spin(listener_test)  # Mantém o nó ativo para ouvir mensagens

    # Destrói o nó e encerra o sistema ROS2 quando o nó é interrompido
    listener_test.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()