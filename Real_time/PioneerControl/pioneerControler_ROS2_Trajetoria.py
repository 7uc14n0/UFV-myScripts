import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import threading
import math
import tkinter as tk
from tkinter import messagebox

# Variáveis globais para posição e orientação
posicao_atual = {'x': 0.0, 'y': 0.0}
orientacao_atual = 0.0

def calcular_distancia(x1, y1, x2, y2):
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

def calcular_angulo(x1, y1, x2, y2):
    return math.atan2(y2 - y1, x2 - x1)

class PioneerController(Node):
    def __init__(self):
        super().__init__('pioneer_controller')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.subscription = self.create_subscription(Odometry, 'pose', self.odometry_callback, 10)
        self.subscription

    def odometry_callback(self, msg):
        global posicao_atual, orientacao_atual
        posicao_atual['x'] = msg.pose.pose.position.x
        posicao_atual['y'] = msg.pose.pose.position.y
        _, _, orientacao_atual = self.euler_from_quaternion(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        )

    def euler_from_quaternion(self, x, y, z, w):
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
        return 0, 0, yaw_z

    def mover_para_ponto(self, x_dest, y_dest):
        global posicao_atual
        twist = Twist()
        taxa_publicacao = 30
        rate = self.create_rate(taxa_publicacao)
        
        while calcular_distancia(posicao_atual['x'], posicao_atual['y'], x_dest, y_dest) > 0.05:
            angulo_desejado = calcular_angulo(posicao_atual['x'], posicao_atual['y'], x_dest, y_dest)
            erro_angular = angulo_desejado - orientacao_atual
            erro_linear = calcular_distancia(posicao_atual['x'], posicao_atual['y'], x_dest, y_dest)
            
            twist.linear.x = min(0.5, erro_linear)
            twist.angular.z = min(0.3, max(-0.3, erro_angular))
            
            self.publisher_.publish(twist)
            rate.sleep()
            
            print(f"Posição: ({posicao_atual['x']:.2f}, {posicao_atual['y']:.2f}) | Distância restante: {erro_linear:.2f}")
        
        self.parar()

    def ajustar_orientacao(self, angulo_desejado):
        global orientacao_atual
        twist = Twist()
        taxa_publicacao = 30
        rate = self.create_rate(taxa_publicacao)
        
        while abs(angulo_desejado - orientacao_atual) > 0.05:
            erro_angular = angulo_desejado - orientacao_atual
            twist.angular.z = min(0.3, max(-0.3, erro_angular))
            self.publisher_.publish(twist)
            rate.sleep()
        
        self.parar()

    def parar(self):
        twist = Twist()
        self.publisher_.publish(twist)
        print("Robô parado.")

# Inicializa o nó ROS 2 em uma thread separada
def ros_thread():
    rclpy.init()
    global ros_node
    ros_node = PioneerController()
    rclpy.spin(ros_node)
    ros_node.destroy_node()
    rclpy.shutdown()

tk_thread = threading.Thread(target=ros_thread)
tk_thread.start()

# Interface gráfica para entrada de coordenadas
def iniciar_movimento():
    coordenadas = []
    for i in range(6):
        x_val = entradas_x[i].get()
        y_val = entradas_y[i].get()
        if x_val and y_val:
            try:
                x, y = float(x_val), float(y_val)
                coordenadas.append((x, y))
            except ValueError:
                messagebox.showerror("Erro", "As coordenadas devem ser números válidos.")
                return
    
    angulo_final = angulo_orientacao.get()
    try:
        angulo_final = math.radians(float(angulo_final))
    except ValueError:
        messagebox.showerror("Erro", "A orientação final deve ser um número válido.")
        return
    
    for x, y in coordenadas:
        ros_node.mover_para_ponto(x, y)
    ros_node.ajustar_orientacao(angulo_final)
    messagebox.showinfo("Concluído", "O robô chegou ao destino!")

root = tk.Tk()
root.title("Controle de Trajetória")

tk.Label(root, text="Digite até 6 coordenadas (x, y) e a orientação final").grid(row=0, columnspan=3)

entradas_x = []
entradas_y = []
for i in range(6):
    tk.Label(root, text=f"Ponto {i+1} (x, y):").grid(row=i+1, column=0)
    entrada_x = tk.Entry(root, width=5)
    entrada_y = tk.Entry(root, width=5)
    entrada_x.grid(row=i+1, column=1)
    entrada_y.grid(row=i+1, column=2)
    entradas_x.append(entrada_x)
    entradas_y.append(entrada_y)

tk.Label(root, text="Orientação final (graus):").grid(row=7, column=0)
angulo_orientacao = tk.Entry(root, width=5)
angulo_orientacao.grid(row=7, column=1)

tk.Button(root, text="Iniciar", command=iniciar_movimento).grid(row=8, columnspan=3)

root.mainloop()
