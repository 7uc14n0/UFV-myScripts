# este script cria um nó ros2 para enviar mensagens de start e stop a um nó específico na rede
#importa as bibliotecas necessárias
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import tkinter as tk

# classe que inicia o nó e cria o publisher
class MsgPublisher(Node):
    def __init__(self):
        super().__init__('msg_publisher')  # nome do nó
        self.publisher_ = self.create_publisher(String, '/volume_request', 10)  # cria o publisher no tópico /volume_request
        
    def send_message(self, data):
        msg = String()
        msg.data = data
        self.publisher_.publish(msg)
        self.get_logger().info('Publicando: "%s"' % msg.data)

    def create_window(self):
        self.window = tk.Tk()
        self.window.title("Controlador de Mensagens")
        tk.Button(self.window, text="Start", command=lambda: self.send_message('start')).pack()
        tk.Button(self.window, text="measure", command=lambda: self.send_message('measure')).pack()
        self.window.mainloop()

def main(args=None):
    rclpy.init(args=args)
    msg_publisher = MsgPublisher()
    msg_publisher.create_window()
    msg_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()