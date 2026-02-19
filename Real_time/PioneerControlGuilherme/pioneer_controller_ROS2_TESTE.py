

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from flask import Flask, request, jsonify
from flask_cors import CORS
import math
import threading
from ultralytics import YOLO
import cv2
from collections import defaultdict
import numpy as np
import time



app = Flask(__name__)
CORS(app)

# Variáveis globais para armazenar a posição e orientação atual do robô
posicao_atual = {'x': 0.0, 'y': 0.0}
orientacao_atual = 0.0

# ============== CONTROLADOR PIONEER ==================================================================================
class PioneerController(Node):
    def __init__(self):
        super().__init__('pioneer_controller')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.subscription = self.create_subscription(
            Odometry,  # Usando Odometry, pois /pose publica esse tipo de mensagem
            'pose',    # Tópico /pose
            self.odometry_callback,
            10)
        self.subscription  # prevent unused variable warning

    def odometry_callback(self, msg):
        global posicao_atual, orientacao_atual
        # Atualiza a posição atual do robô
        posicao_atual['x'] = msg.pose.pose.position.x
        posicao_atual['y'] = msg.pose.pose.position.y

        # Atualiza a orientação atual do robô
        orientation_q = msg.pose.pose.orientation
        roll, pitch, yaw = self.euler_from_quaternion(
            orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w)
        orientacao_atual = yaw
        # self.get_logger().info(f"Posição atual: {posicao_atual}, Orientação atual: {orientacao_atual} rad")

    def euler_from_quaternion(self, x, y, z, w):
        """
        Converte quaternion para ângulos de Euler (roll, pitch, yaw).
        """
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

    def mover_para_frente(self, distancia):
        global posicao_atual

        twist = Twist()
        velocidade = 0.5
        taxa_publicacao = 30
        # twist.linear.x = velocidade
        rate = self.create_rate(taxa_publicacao)

        # Armazena a posição inicial
        posicao_inicial = posicao_atual.copy()

        # Calcula a distância percorrida
        distancia_percorrida = 0.0

        erro = distancia - distancia_percorrida
        
        while erro > 0.01:
            self.publisher_.publish(twist)
            rate.sleep()

            # Atualiza a distância percorrida
            distancia_percorrida = math.sqrt(
                (posicao_atual['x'] - posicao_inicial['x']) ** 2 +
                (posicao_atual['y'] - posicao_inicial['y']) ** 2
            )

            erro = distancia - distancia_percorrida

            twist.linear.x = math.tanh(erro * velocidade)

            self.get_logger().info(f"Distância percorrida: {distancia_percorrida} metros")

        self.parar()

    def girar(self, angulo):
        global orientacao_atual

        twist = Twist()
        taxa_publicacao = 100
        rate = self.create_rate(taxa_publicacao)

        # Calcula o ângulo desejado
        angulo_desejado = orientacao_atual + math.radians(angulo)
        angulo_desejado = self.normalizar_angulo(angulo_desejado)

        # Define a velocidade angular
        twist.angular.z = 0.2 if angulo > 0 else -0.2

        # Loop até atingir o ângulo desejado
        while abs(self.normalizar_angulo(angulo_desejado - orientacao_atual)) > 0.05:
            self.publisher_.publish(twist)
            rate.sleep()
            self.get_logger().info(f"Ângulo desejado: {angulo_desejado}, Orientação atual: {orientacao_atual}, Erro: {abs(self.normalizar_angulo(angulo_desejado - orientacao_atual))}")

        self.parar()

    def normalizar_angulo(self, angulo):
        """
        Normaliza o ângulo para o intervalo [-pi, pi].
        """
        while angulo > math.pi:
            angulo -= 2 * math.pi
        while angulo < -math.pi:
            angulo += 2 * math.pi
        return angulo

    def parar(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.publisher_.publish(twist)
        self.get_logger().info("Robô parado")
# ===============================================================================================================        

# ============== CLASSIFICADOR ==================================================================================
class ClassifierLibras:
    def __init__(self, model, seguir, rastro):
        self.model = YOLO(model)
        self.seguir = seguir
        self.rastro = rastro
        self.track_history = defaultdict(lambda: [])
        self.cap = cv2.VideoCapture(0)
        
    def main(self):
        # Exibir a mensagem "Captura Iniciada" por 1 segundo
        start_time = time.time()
        while time.time() - start_time < 1:
            success, img = self.cap.read()
            if success:
                # Adicionar a mensagem na imagem
                cv2.putText(img, "Captura Iniciada", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
                cv2.imshow("Tela", img)
            cv2.waitKey(1)

        # Iniciar a classificação por 2 segundos
        classification_results = None
        detected_class = None  # Variável para armazenar a classe detectada
        start_time = time.time()
        while time.time() - start_time < 2:
            success, img = self.cap.read()
            if success:
                if self.seguir:
                    results = self.model.track(img, persist=True)
                else:
                    results = self.model(img)

                # Processar os resultados
                for result in results:
                    img = result.plot()  # Visualizar os resultados no frame
                    classification_results = img  # Salvar o último resultado para exibição posterior

                    # Capturar a classe detectada
                    if result.boxes is not None and len(result.boxes) > 0:
                        detected_class_id = result.boxes.cls[0].item()  # ID da classe detectada
                        detected_class = result.names[detected_class_id]  # Nome da classe detectada

                cv2.imshow("Tela", img)
            cv2.waitKey(1)

        # Exibir o resultado da classificação por 2 segundos (congelar a imagem)
        if classification_results is not None:
            start_time = time.time()
            while time.time() - start_time < 2:
                cv2.imshow("Tela", classification_results)
                cv2.waitKey(1)

        # Fechar a câmera
        self.cap.release()
        cv2.destroyAllWindows()
        print("Câmera desligada")

        # Retornar a classe detectada
        if detected_class is not None:
            print(f"Classe detectada: {detected_class}")
            return detected_class
        else:
            print("Nenhuma classe detectada.")
            return None
    
def classificador_gestos():
    try:
        # Inicializa o classificador
        classifier = ClassifierLibras(
            model="D:\\CROS\\blockly-ROS-project\\Gesture_Recognition\\libras\\runs\\detect\\train\\weights\\best.pt",
            seguir=True,
            rastro=False
        )
        
        # Executa a classificação
        resultado = classifier.main()
        
        # Retorna o resultado da classificação
        return resultado
    except Exception as e:
        print(f"Erro ao classificar gestos: {str(e)}")
        return None
# ================================================================================================



# Inicializa o nó ROS 2 em uma thread separada
def ros_thread():
    rclpy.init()
    global ros_node
    ros_node = PioneerController()
    rclpy.spin(ros_node)
    ros_node.destroy_node()
    rclpy.shutdown()

thread = threading.Thread(target=ros_thread)
thread.start()

# ============== ROTA PARA O CONTROLADOR ==================================================================================
# Adicione no início do arquivo, com outras variáveis globais
last_gesture_result = None  # ← Adicione esta linha

@app.route('/execute', methods=['POST'])
def executar():
    global last_gesture_result
    
    try:
        data = request.get_json()
        print("Comandos recebidos:", data)

        if not isinstance(data, list):
            return jsonify(status="Erro: Esperado um array de comandos"), 400

        resultados = []
        for comando in data:
            try:
                action = comando.get('action')
                if not action:
                    raise ValueError("Comando sem ação especificada")
                
                print(f"Processando ação: {action}")

                # Tratamento condicional
                if action == "conditional_execution":
                    condition = comando.get('condition', 'False')
                    condition = condition.replace('resultado', 'last_gesture_result')
                    condition_result = eval(condition)
                    
                    print(f"Condição '{condition}' avaliada como: {condition_result}")
                    
                    if condition_result:
                        # Processa todos os comandos internos genericamente
                        for cmd in comando.get('commands', []):
                            cmd_result = execute_generic_command(cmd)
                            resultados.append(cmd_result)
                    continue

                # Processamento genérico para comandos normais
                resultados.append(execute_generic_command(comando))

            except Exception as e:
                print(f"Erro ao processar comando: {str(e)}")
                resultados.append({
                    "status": f"Erro no comando: {str(e)}",
                    "error": True,
                    "original_command": comando
                })

        return jsonify(resultados)

    except Exception as e:
        print(f"Erro geral no endpoint: {str(e)}")
        return jsonify({
            "status": f"Erro interno no servidor: {str(e)}",
            "error": True
        }), 500

def execute_generic_command(cmd):
    """Função genérica para executar qualquer comando"""
    action = cmd.get('action')
    
    # Comandos especiais (que precisam de tratamento específico)
    if action == "classificar_gestos":
        global last_gesture_result
        last_gesture_result = classificador_gestos()
        return {
            "status": "Classificação de gesto realizada",
            "resultado": last_gesture_result,
            "action": action
        }
    
    # Comandos do robô (genéricos)
    elif action in ["move_forward", "turn", "stop"]:
        # Mapeamento de ações para funções do robô
        action_map = {
            "move_forward": (ros_node.mover_para_frente, "distance"),
            "turn": (ros_node.girar, "angle"), 
            "stop": (ros_node.parar, None)
        }
        
        func, param = action_map[action]
        if param:
            param_value = cmd.get(param, 0)
            func(param_value)
        else:
            func()
        
        return {
            "status": f"Comando {action} executado com sucesso",
            "action": action,
            **({param: param_value} if param else {})
        }
    
    # Comando não reconhecido
    return {
        "status": f"Ação não implementada: {action}",
        "error": True,
        "action": action
    }



# ===========================================================================================================================    

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=5000)