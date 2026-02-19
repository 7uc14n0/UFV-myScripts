#!/usr/bin/env python3

# Inclusão de bibliotecas
import time # Importa a biblioteca time para adicionar delays

import rclpy # Importa a biblioteca rospy para criar nós ROS
from rclpy.node import Node # Importa a classe Node para criar nós ROS
from dobot_msgs_v3.srv import GetPose # Importa o serviço SetPTPWithLCmd para enviar comandos de movimento ao robô
from dobot_msgs_v3.srv import JointMovJ
from std_msgs.msg import String
import sys # Usado para o loop interativo
from std_msgs.msg import Float64MultiArray



# =============================================================================
# --- CLASSE DO ORGANIZADOR DE CAIXAS (RoboticSorter) ---
# =============================================================================

# --- Define os nomes dos pontos (CONSTANTES) ---
# Estes são os "nomes" que o Sorter usa.
POINT_MEASURE = "Go to 'Measure' point (above new box)"
POINT_TAKE_BOX = "Go to 'Take Box' point (grip new box)"
POINT_ADJUST = "Go to 'Adjust' point (above slots)"
POINT_CHANGE_ABOVE = "Go to 'Change Area Above' point"
POINT_SLOT_1 = "Place in 'Slot 1'"
POINT_SLOT_2 = "Place in 'Slot 2'"
POINT_SLOT_3 = "Place in 'Slot 3'"
POINT_SLOT_4 = "Place in 'Slot 4'"
POINT_CHANGE_SLOT = "Place in 'Change Area Slot' (temporary)"
SLOT_POINTS = [POINT_SLOT_1, POINT_SLOT_2, POINT_SLOT_3, POINT_SLOT_4]
CTRL_START = False


class RoboticSorter(Node):
    """
    Gerencia o estado dos 4 slots e calcula os movimentos do robô
    necessários para inserir uma nova caixa em ordem.
    """
    global CTRL_START
    def __init__(self):    
        self.slots = [0, 0, 0, 0]
        self.change_area = 0
        print("Robotic Sorter initialized. Slots: [0, 0, 0, 0]\n")
        
    def start_messages(self):
        # Inicializa o Node base antes de criar subscriptions
        super().__init__('robotic_sorter')
        
        # Esperar o pedido de volume do pioneer
        self.msgReceiver = self.create_subscription(String, '/volume_request', self.start_callback, 10)
        self.volume = False
        
        # Receber medição
        self.msgVolume = self.create_subscription(Float64MultiArray, '/volume_topic', self.volume_callback, 10)
        self.volumeValue = True

        self.msgPublisher = self.create_publisher(String, '/string', 10)
        self.seq_msg= 0
        self.seq_msg_processed = 0
            
    def wait_for_start_signal(self):
        self.volume = False # Reset flag to wait for a NEW message
        self.get_logger().info("--- Waiting for 'volume' message to process next box... ---")
        
        # Blocks here until self.volume becomes True via callback
        self.get_logger().info("msg_processed: %d | msg: %d" % (self.seq_msg_processed, self.seq_msg))
        while (rclpy.ok() and (self.seq_msg_processed == self.seq_msg)):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.seq_msg_processed = self.seq_msg
        CTRL_START = True
        self.get_logger().info("Start confirmed! Proceeding to input.")
        

    def start_callback(self, msg):
        print(msg.data)
        if msg.data == "measure":
            self.seq_msg += 1
            self.get_logger().info("Recebido comando Measure!")
            self.volume = True
        else:
            self.get_logger().info("Recebido comando STOP!")
            self.volume = False
            
    def volume_callback(self, msg):
        print('msg.data',msg.data)
        if self.volumeValue:
            try:
                print('msg.data[0]', msg.data[0])
                self.volumeValue = msg.data[0]
            except ValueError:
                self.get_logger().error("Valor de volume inválido recebido: %s" % msg.data)
        else:
            self.get_logger().info("Ignorando volume recebido, não em modo de medição.")
            
    
            
    def get_current_state(self):
        return f"Current Slots: {self.slots}"

    # --- Funções "Helpers" Internas ---
    
    def _get_new_box(self):
        return [POINT_MEASURE, POINT_TAKE_BOX]

    def _place_in_slot(self, slot_index):
        return [POINT_ADJUST, SLOT_POINTS[slot_index]]

    def _place_in_change_area(self):
        return [POINT_CHANGE_ABOVE, POINT_CHANGE_SLOT]

    def _get_from_change_area(self):
        return [POINT_CHANGE_ABOVE, POINT_CHANGE_SLOT]

    def _move_box_between_slots(self, from_index, to_index):
        return [
            POINT_ADJUST,
            SLOT_POINTS[from_index],
            POINT_ADJUST,
            SLOT_POINTS[to_index],
        ]

    # --- Função Pública Principal ---
    def add_box(self, new_box_size):
        if not isinstance(new_box_size, int) or new_box_size < 1:
            print(f"  [ERROR: Invalid box size: {new_box_size}. Must be a positive integer.]")
            return []

        print(f"--- Processing new box of size: {new_box_size} ---")
        movements = []
        movements.extend(self._get_new_box())

        insert_index = -1
        for i in range(len(self.slots)):
            if self.slots[i] == 0:
                insert_index = i
                break
            if new_box_size < self.slots[i]:
                insert_index = i
                break
        
        # CASE 1: Slots full (Error case)
        if insert_index == -1:
            print("  [Logic: Slots are full and this box is largest. Cannot place.]")
            movements.extend(self._place_in_change_area())
            # Optional: Return to measure point even on failure? 
            # If yes, uncomment the next two lines:
            # movements.append(POINT_ADJUST) 
            # movements.append(POINT_MEASURE)
            return movements

        # CASE 2: Simple Insert
        if self.slots[insert_index] == 0:
            print(f"  [Logic: Simple insert at empty slot {insert_index + 1}]")
            movements.extend(self._place_in_slot(insert_index))
            self.slots[insert_index] = new_box_size
            
            # ### NEW: Return to start ###
            movements.append(POINT_ADJUST)   # Lift arm safely up
            movements.append(POINT_MEASURE)  # Go back to start
            return movements

        # CASE 3: Shuffle Insert
        print(f"  [Logic: Shuffle required. Target slot {insert_index + 1} is occupied.]")
        if self.slots[3] != 0:
            print("  [Logic: ERROR! Cannot shuffle, last slot is full.]")
            movements.extend(self._place_in_change_area())
            return movements
        
        print("  - Moving new box to change area")
        movements.extend(self._place_in_change_area())
        self.change_area = new_box_size

        last_occupied_index = -1
        for i in range(len(self.slots) - 1, -1, -1):
            if self.slots[i] != 0:
                last_occupied_index = i
                break

        for i in range(last_occupied_index, insert_index - 1, -1):
            print(f"  - Shuffling: Moving box from slot {i + 1} to {i + 2}")
            movements.extend(self._move_box_between_slots(i, i + 1))
            self.slots[i + 1] = self.slots[i]
            self.slots[i] = 0

        print("  - Retrieving new box from change area")
        movements.extend(self._get_from_change_area())
        self.change_area = 0

        print(f"  - Placing new box in final slot {insert_index + 1}")
        movements.extend(self._place_in_slot(insert_index))
        self.slots[insert_index] = new_box_size
        
        ### Return to start ###
        movements.append(POINT_ADJUST)   # Lift arm safely up
        movements.append(POINT_MEASURE)  # Go back to start
        
        return movements

# =============================================================================
# --- DEFINIÇÃO DOS PONTOS DO ROBÔ ---
# =============================================================================

# !!! IMPORTANTE !!!
# Preencha este dicionário com as coordenadas (dPoses) reais do seu robô.
# As chaves (ex: POINT_MEASURE) DEVEM ser as mesmas strings da classe Sorter.

ROBOT_POINTS_DATABASE = {
    # Pose inicial (para onde o robô vai no começo)
    "INITIAL_POSE": [0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0],
    
    # Pontos de "pegar" a caixa
    POINT_MEASURE: [12.610082,
                    -22.007996,
                    -36.182922,
                    -30.354858,
                    89.204308,
                    -0.461888], # Ex: Ponto alto acima da caixa
    POINT_TAKE_BOX: [12.1333,
            -67.1463,
            -53.4633,
            29.0278,
            93.3653,
            -0.0255], # Ex: Ponto baixo para pegar
    
    # Pontos da "Área de Troca"
    POINT_CHANGE_ABOVE: [-229.1447,
            -46.2188,
            -51.2931,
            12.3037,
            93.3664,
            -0.0255], # Ponto seguro
    POINT_CHANGE_SLOT: [-234.0708,
            -98.9628,
            -41.4079,
            47.0436,
            93.8889,
            -0.0253], # Ponto de largar

    # Ponto de "Ajuste" (ponto seguro acima dos slots)
    POINT_ADJUST: [-110.9599,
            -42.4403,
            -53.4256,
            29.0344,
            93.3654,
            -0.0255],

    # Pontos dos 4 Slots
    POINT_SLOT_1: [-58.8243,
            -120.0554,
            -3.4159,
            34.6894,
            93.366,
            -0.0255],
    POINT_SLOT_2: [-85.42,
            -120.0253,
            -3.4125,
            34.6895,
            93.366,
            -0.0255],
    POINT_SLOT_3: [-109.8854,
            -120.0254,
            -3.4126,
            34.6898,
            93.366,
            -0.0255], # Mude para as poses reais
    POINT_SLOT_4: [-143.0147,
            -120.0254,
            -3.4126,
            34.6898,
            93.366,
            -0.0255], # Mude para as poses reais
}

# =============================================================================
# --- CLASSE DO CONTROLADOR ROS2 (Controller_CR3) ---
# =============================================================================

class Controller_CR3(Node):
    def __init__(self):
        super().__init__('Controller_CR3') 
            
        self.get_logger().info('Iniciando conexão com os serviços do Dobot...')
        
        self.client_pose = self.create_client(GetPose, '/dobot_bringup_v3/srv/GetPose')
        while not self.client_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço GetPose não disponível, esperando...')
            
        self.client_move = self.create_client(JointMovJ, '/dobot_bringup_v3/srv/JointMovJ')
        while not self.client_move.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço JointMovJ não disponível, esperando...')
        
        self.get_logger().info('Controlador do Robô pronto.')
        
            
    
    def getPose(self):
        req = GetPose.Request()  
        future = self.client_pose.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        resp = future.result()
        pose_str = getattr(resp, 'pose', None)
        if pose_str is not None:
            pose_values = pose_str.strip('{}').split(',')
            pose_x = float(pose_values[0])
            pose_y = float(pose_values[1])
            pose_z = float(pose_values[2])
            pose_rx = float(pose_values[3])
            pose_ry = float(pose_values[4])
            pose_rz = float(pose_values[5])
            return [pose_x, pose_y, pose_z, pose_rx, pose_ry, pose_rz]
        else:
            self.get_logger().error('Falha ao obter pose do robô')
            return None
        
    def inicialPose(self):       
        initial_dpose = ROBOT_POINTS_DATABASE.get("INITIAL_POSE")
        if initial_dpose:
            self.get_logger().info('Movendo para a Pose Inicial...')
            self.move_cr3(initial_dpose)
        else:
            self.get_logger().error('Pose "INITIAL_POSE" não definida no dicionário!')

    def move_cr3(self, dPose):
            jmovj  = JointMovJ.Request()
            jmovj.j1 = dPose[0]
            jmovj.j2 = dPose[1]
            jmovj.j3 = dPose[2]
            jmovj.j4 = dPose[3]
            jmovj.j5 = dPose[4]
            jmovj.j6 = dPose[5]
            self.client_move.call_async(jmovj)
        
    def poseCheck(self, target_pose, tol_trans=3.0, tol_rot=3.0):
        current_pose = self.getPose()
        if not current_pose:
            self.get_logger().warn('Não foi possível verificar a pose, pulando checagem.')
            return True # Retorna True para não travar o loop, mas loga o erro

        def ang_diff(angle1, angle2):
            diff = angle1 - angle2
            return (diff + 180) % 360 - 180
        
        if (abs(current_pose[0]-target_pose[0]) <= tol_trans and
               abs(current_pose[1]-target_pose[1]) <= tol_trans and
               abs(current_pose[2]-target_pose[2]) <= tol_trans and
               ang_diff(current_pose[3], target_pose[3]) <= tol_rot and
               ang_diff(current_pose[4], target_pose[4]) <= tol_rot and
               ang_diff(current_pose[5], target_pose[5]) <= tol_rot):
               return True
        else:
            return False

# =============================================================================
# --- FUNÇÃO DE EXECUÇÃO DA SEQUÊNCIA ---
# =============================================================================

def execute_move_sequence(moves_list, controller_node, points_db, test_mode):
    """
    Executa uma lista de movimentos, seja no robô real ou em modo de teste.
    
    :param moves_list: Lista de strings (nomes dos pontos) vinda do RoboticSorter.
    :param controller_node: A instância do nó Controller_CR3 (ou None se test_mode=True).
    :param points_db: O dicionário ROBOT_POINTS_DATABASE.
    :param test_mode: Booleano (True para simular, False para mover o robô).
    """
    
    if not moves_list:
        print("  Nenhum movimento gerado.")
        return

    print("  Robô deve executar as seguintes ações em ordem:")
    
    for i, move_name in enumerate(moves_list):
        # 1. Obter as coordenadas do ponto
        target_pose = points_db.get(move_name)
        
        if target_pose is None:
            print(f"    [ERRO] Ponto '{move_name}' não definido no ROBOT_POINTS_DATABASE!")
            continue # Pula para o próximo movimento

        # 2. Executar a ação (Modo de Teste ou Modo Real)
        if test_mode:
            # --- MODO DE TESTE ---
            print(f"    {i + 1}. [TESTE] Movendo para: {move_name}")
            print(f"          -> Coordenadas: {target_pose}")
            time.sleep(1) # Simula o tempo de movimento
        
        else:
            # --- MODO REAL (ROBÔ) ---
            controller_node.get_logger().info(f"Executando {i + 1}/{len(moves_list)}: {move_name}")
            
            # Envia o comando de movimento
            controller_node.move_cr3(target_pose)
            
            # Espera o robô chegar (usando a lógica do seu main original)
            arrived = False
            while not arrived:
                time.sleep(2)
                arrived = True
                
                # arrived = controller_node.poseCheck(target_pose)
                # if not arrived:
                #     controller_node.get_logger().info(f"  ...Aguardando robô chegar em '{move_name}'...")
                #     time.sleep(1) # Espera 1 segundo antes de verificar novamente
            
            controller_node.get_logger().info(f"  -> Chegou em '{move_name}'.")

    print(f"\nSequência de {len(moves_list)} movimentos concluída.\n" + "="*40)


# =============================================================================
# --- FUNÇÃO PRINCIPAL (main) ---
# =============================================================================

def main(args=None):
    global CTRL_START
    # --- Pergunta sobre o Modo de Teste ---
    controller_node = None
    connect_to_robot = False
    
    try:
        choice = input("Deseja conectar ao robô? (s/n): ").strip().lower()
        if choice == 's' or choice == 'sim':
            connect_to_robot = True
        else:
            print("\n*** INICIANDO EM MODO DE TESTE (SIMULAÇÃO) ***\n")
            
    except KeyboardInterrupt:
        print("\nPrograma encerrado.")
        return

    # --- Inicialização (se for modo real) ---
    if connect_to_robot:
        print("Iniciando ROS2 e conectando ao robô...")
        rclpy.init(args=args)
        controller_node = Controller_CR3()
        
        # Coloca o robô na posição inicial
        controller_node.inicialPose()
        
        # Aguardar que o robô atinja a pose inicial
        try:
            input("Pressione Enter quando o robô atingir a pose inicial...")
            # --- NOVO TRECHO: Mover para Pose de Medição imediatamente ---
            print(">>> Movendo para a Posição de Medição (Aguardando Mensagem)...")
            pose_medicao = ROBOT_POINTS_DATABASE.get(POINT_MEASURE)
            controller_node.move_cr3(pose_medicao)
            
            
        except KeyboardInterrupt:
            print("\nEncerrando...")
            controller_node.destroy_node()
            rclpy.shutdown()
            return
    
    # --- Inicializa o Sorter ---
    sorter = RoboticSorter()
    
    if not connect_to_robot:
        rclpy.init(args=args)
        RoboticSorter.start_messages(sorter)
    
    RoboticSorter.start_messages(sorter)
    # --- Loop Interativo Principal ---
    try:
        while True:
            print(f"Estado Atual: {sorter.get_current_state()}")
            sorter.wait_for_start_signal()
            
            print("Entre com o tamanho da nova caixa (ex: 5, 20). (Digite 'q' para sair)")
            user_input = input("Tamanho da caixa: ")
            
            #if not CTRL_START:
            #Envia mensagem de start para o robô
            start_msg = String()
            start_msg.data = "start"
            sorter.msgPublisher.publish(start_msg)
            sorter.get_logger().info('Publicando: "%s"' % start_msg.data)
            #CTRL_START = True

            if user_input.lower() == 'q' or user_input.lower() == 'quit':
                print("Encerrando programa.")
                break
            
            try:
                box_size = int(user_input)
                
                # 1. Calcular a lista de movimentos
                moves = sorter.add_box(box_size)
                
                # 2. Executar a lista de movimentos
                execute_move_sequence(
                    moves_list=moves,
                    controller_node=controller_node,
                    points_db=ROBOT_POINTS_DATABASE,
                    test_mode=(not connect_to_robot) # test_mode é o oposto de connect_to_robot
                )

            except ValueError:
                print(f"  [ERROR: Entrada inválida. Por favor, digite um número ou 'q'.]")
            except Exception as e:
                print(f"Ocorreu um erro inesperado: {e}")

    except KeyboardInterrupt:
        print("\nPrograma interrompido pelo usuário.")
    
    # finally:
    #     # --- Encerra a conexão (se estiver conectado) ---
    #     if connect_to_robot and controller_node:
    #         print("Desconectando do robô e encerrando o nó ROS...")
    #         controller_node.destroy_node()
    #         rclpy.shutdown()

if __name__ == '__main__':
    main()