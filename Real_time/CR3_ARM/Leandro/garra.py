# Este script cria um nó ROS2 foxy para acionar a garra do robô CR3.
# Adaptado para usar RPi.GPIO e resolver o problema de desligamento do relé.
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import RPi.GPIO as GPIO  # Usamos a lib nativa para ter controle total
import time

# Define o pino GPIO (BCM). 
# CONFIRME SE É 17 (Pino Físico 11) OU 4 (Pino Físico 7)
RELE_PIN = 17       

class GarraController(Node):
    def __init__(self):
        super().__init__('garra_controller')
        
        # --- CONFIGURAÇÃO GPIO ---
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        
        # Estado Inicial: Define como INPUT (Alta Impedância) para garantir que comece desligado
        GPIO.setup(RELE_PIN, GPIO.IN)
        # -------------------------

        self.subscription = self.create_subscription(
            String,
            '/garra_command',
            self.listener_callback,
            10)
        
        self.get_logger().info(f'Nó da Garra iniciado no pino {RELE_PIN}. Aguardando comandos...')

    def listener_callback(self, msg):
        command = msg.data.lower()
        if command == 'abrir':
            self.abrir_garra()
        elif command == 'fechar':
            self.fechar_garra()
        else:
            self.get_logger().warn(f'Comando desconhecido: {command}')

    def abrir_garra(self):
        self.get_logger().info('Executando: ABRIR GARRA (Ligar Relé)')
        # Para LIGAR: Define como SAÍDA e joga 0V (GND)
        # (Lógica Active Low padrão de módulos relé)
        GPIO.setup(RELE_PIN, GPIO.OUT)
        GPIO.output(RELE_PIN, GPIO.LOW)
        self.get_logger().info('Status: Relé Ativado.')

    def fechar_garra(self):
        self.get_logger().info('Executando: FECHAR GARRA (Desligar Relé)')
        # Para DESLIGAR: Define como ENTRADA.
        # Isso "corta" o fio eletronicamente, removendo a voltagem residual de 1.7V
        GPIO.setup(RELE_PIN, GPIO.IN) 
        self.get_logger().info('Status: Relé Desativado.')

def main(args=None):
    rclpy.init(args=args)
    garra_controller = GarraController()
    try:
        rclpy.spin(garra_controller)
    except KeyboardInterrupt:
        pass
    finally:
        # Garante a limpeza dos pinos ao sair
        garra_controller.get_logger().info('Encerrando nó e limpando GPIO...')
        GPIO.cleanup()
        garra_controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()