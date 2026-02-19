# Este script é um código para testar um publisher ROS2 que envia mensagens para um tópico específico.
# Ele utiliza ROS2 para se comunicar e enviar mensagens do tipo string e float.
# O código define uma classe PublisherTest que cria um nó ROS2 e publica mensagens em dois tópicos.
# No final do código, o nó é inicializado e executado para enviar as mensagens
import rclpy  # Importa a biblioteca rclpy para criar nós ROS2
from rclpy.node import Node  # Importa a classe Node para criar nós ROS2
from std_msgs.msg import String  # Importa a mensagem String do pacote std_msgs
from std_msgs.msg import Float32  # Importa a mensagem Float32 do pacote std_msgs 
from std_msgs.msg import Float32MultiArray  # Importa a mensagem Float32 do pacote std_msgs

# Define a classe PublisherTest que herda de Node
class PublisherTest(Node):
    def __init__(self):
        super().__init__('publisher_test')  # Inicializa a classe base Node com o nome 'publisher_test'
        # Cria um publisher para o tópico '/test_topic' com a mensagem String
        self.publisher_ = self.create_publisher(String, '/test_topic', 10)
        # Cria um publisher para o tópico '/float_topic' com a mensagem Float32
        self.float_publisher_ = self.create_publisher(Float32, '/float_topic', 10)
         # Publicador da lista de floats
        self.pose_pub = self.create_publisher(Float32MultiArray, 'pose_topic', 10)
        
        timer_period = 1.0  # Define o período do timer em segundos
        self.timer = self.create_timer(timer_period, self.timer_callback)  # Cria um timer que chama a função de callback periodicamente
        self.i = 0  # Inicializa um contador

    # Função de callback que é chamada periodicamente pelo timer
    def timer_callback(self):
        msg = String()  # Cria uma nova mensagem String
        msg.data = f'Hello, world! {self.i}'  # Define o conteúdo da mensagem
        self.publisher_.publish(msg)  # Publica a mensagem no tópico '/test_topic'
        self.get_logger().info(f'Publicado: "{msg.data}"')  # Loga a mensagem publicada

        float_msg = Float32()  # Cria uma nova mensagem Float32
        float_msg.data = float(self.i) * 1.1  # Define o conteúdo da mensagem como um float
        self.float_publisher_.publish(float_msg)  # Publica a mensagem no tópico '/float_topic'
        self.get_logger().info(f'Publicado Float: "{float_msg.data}"')  # Loga a mensagem Float publicada
        
        # ---- Lista de 6 floats ----
        pose = [340.0, -230.7, 438.6, -58.1, -89.1, 148.6]

        msg_pose = Float32MultiArray()
        msg_pose.data = pose

        self.pose_pub.publish(msg_pose)
        self.get_logger().info(f"Enviando pose: {pose}")

        self.i += 1  # Incrementa o contador
        
def main(args=None):
    rclpy.init(args=args)  # Inicializa o sistema ROS2
    publisher_test = PublisherTest()  # Cria uma instância do PublisherTest
    rclpy.spin(publisher_test)  # Mantém o nó ativo para publicar mensagens

    # Destrói o nó e encerra o sistema ROS2 quando o nó é interrompido
    publisher_test.destroy_node()
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()