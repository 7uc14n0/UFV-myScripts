import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import threading
import math
import time
import tkinter as tk
from tkinter import messagebox

# Variáveis globais para armazenar a posição e orientação atual do robô
posicao_atual = {'x': 0.0, 'y': 0.0}
orientacao_atual = 0.0
executando = False  # Flag para controle do botão de parar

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

        orientation_q = msg.pose.pose.orientation
        roll, pitch, yaw = self.euler_from_quaternion(orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w)
        orientacao_atual = yaw
        
        self.get_logger().info(f"Posição Atual: x={posicao_atual['x']:.2f}, y={posicao_atual['y']:.2f}, Orientação Atual: {math.degrees(orientacao_atual):.2f}°")

    def euler_from_quaternion(self, x, y, z, w):
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = math.atan2(t0, t1)

        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = math.asin(t2)

        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)

        return roll_x, pitch_y, yaw_z

    def mover_para(self, x_dest, y_dest):
        global executando
        velocidade = 0.3
        taxa_publicacao = 30
        rate = self.create_rate(taxa_publicacao)

        while executando:
            distancia = math.sqrt((x_dest - posicao_atual['x'])**2 + (y_dest - posicao_atual['y'])**2)
            if distancia < 0.05:
                break

            angulo_desejado = math.atan2(y_dest - posicao_atual['y'], x_dest - posicao_atual['x'])
            erro_angular = angulo_desejado - orientacao_atual
            erro_angular = self.normalizar_angulo(erro_angular)

            twist = Twist()
            twist.linear.x = velocidade
            twist.angular.z = erro_angular * 1.5
            self.publisher_.publish(twist)
            
            self.get_logger().info(f"Distância Restante: {distancia:.2f} m")
            rate.sleep()
        self.parar()

    def ajustar_orientacao(self, orientacao_final):
        global executando
        taxa_publicacao = 30
        rate = self.create_rate(taxa_publicacao)
        angulo_desejado = math.radians(orientacao_final)

        while executando and abs(self.normalizar_angulo(angulo_desejado - orientacao_atual)) > 0.05:
            twist = Twist()
            twist.angular.z = 0.3 if angulo_desejado > orientacao_atual else -0.3
            self.publisher_.publish(twist)
            rate.sleep()
        self.parar()
        self.get_logger().info(f"Orientação Final: {orientacao_final}° atingida!")

    def normalizar_angulo(self, angulo):
        while angulo > math.pi:
            angulo -= 2 * math.pi
        while angulo < -math.pi:
            angulo += 2 * math.pi
        return angulo

    def parar(self):
        global executando
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.publisher_.publish(twist)
        executando = False
        self.get_logger().info("Robô parado!")

def iniciar_movimento():
    global executando
    if executando:
        return
    executando = True
    coordenadas = [(float(entry_x[i].get()), float(entry_y[i].get())) for i in range(len(entry_x)) if entry_x[i].get() and entry_y[i].get()]
    orientacao_final = float(entry_orientacao.get())

    for x, y in coordenadas:
        if not executando:
            break
        ros_node.mover_para(x, y)

    if executando:
        ros_node.ajustar_orientacao(orientacao_final)

def parar_movimento():
    global executando
    executando = False
    ros_node.parar()

def ros_thread():
    rclpy.init()
    global ros_node
    ros_node = PioneerController()
    rclpy.spin(ros_node)
    ros_node.destroy_node()
    rclpy.shutdown()

thread = threading.Thread(target=ros_thread)
thread.start()

root = tk.Tk()
root.title("Controle do Robô")

frame = tk.Frame(root)
frame.pack(padx=10, pady=10)

entry_x, entry_y = [], []
for i in range(6):
    tk.Label(frame, text=f"Ponto {i+1} (X, Y):").grid(row=i, column=0, padx=5, pady=5)
    ex = tk.Entry(frame, width=5)
    ey = tk.Entry(frame, width=5)
    ex.grid(row=i, column=1, padx=5, pady=5)
    ey.grid(row=i, column=2, padx=5, pady=5)
    entry_x.append(ex)
    entry_y.append(ey)

tk.Label(frame, text="Orientação Final (°):").grid(row=6, column=0, padx=5, pady=5)
entry_orientacao = tk.Entry(frame, width=5)
entry_orientacao.grid(row=6, column=1, padx=5, pady=5)

tk.Button(frame, text="Iniciar", command=iniciar_movimento).grid(row=7, column=0, padx=5, pady=5)
tk.Button(frame, text="Parar", command=parar_movimento).grid(row=7, column=1, padx=5, pady=5)

root.mainloop()
