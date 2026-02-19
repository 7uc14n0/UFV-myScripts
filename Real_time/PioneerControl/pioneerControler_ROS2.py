

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import tkinter as tk

class PioneerController(Node):
    def __init__(self):
        super().__init__('pioneer_controller')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
    
    def mover(self, linear=0.0, angular=0.0):
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.publisher_.publish(twist)

    def parar(self):
        self.mover(0.0, 0.0)

class RobotGUI:
    def __init__(self, controller):
        self.controller = controller
        self.root = tk.Tk()
        self.root.title("Controle do Robô")
        
        tk.Button(self.root, text="Frente", command=lambda: self.controller.mover(0.75, 0.0)).pack()
        tk.Button(self.root, text="Esquerda", command=lambda: self.controller.mover(0.0, 0.75)).pack()
        tk.Button(self.root, text="Direita", command=lambda: self.controller.mover(0.0, -0.75)).pack()
        tk.Button(self.root, text="Trás", command=lambda: self.controller.mover(-0.75, 0.0)).pack()
        tk.Button(self.root, text="Parar", command=self.controller.parar).pack()
    
    def run(self):
        self.root.mainloop()

def main():
    rclpy.init()
    controller = PioneerController()
    gui = RobotGUI(controller)
    gui.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
