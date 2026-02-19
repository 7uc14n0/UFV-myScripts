#!/usr/bin/env python3

# Inclusão de bibliotecas
import time 
import select
import sys
import rclpy 
from rclpy.node import Node 
from dobot_msgs_v3.srv import GetPose 
from dobot_msgs_v3.srv import JointMovJ
from std_msgs.msg import String
from std_msgs.msg import Float64MultiArray


# =============================================================================
# --- CLASSE DO ORGANIZADOR DE CAIXAS (RoboticSorter) ---
# =============================================================================

# --- Define os nomes dos pontos (CONSTANTES DE MOVIMENTO) ---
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

# --- Define as Ações da Garra (CONSTANTES DE AÇÃO) ---
ACTION_GRIP = "!!! LIGANDO GARRA !!!"
ACTION_RELEASE = "!!! DESLIGANDO GARRA !!!"

CTRL_START = False


class RoboticSorter(Node):
    """
    Gerencia o estado dos 4 slots e calcula os movimentos do robô.
    Trabalha com valores FLOAT para precisão do LiDAR.
    """
    global CTRL_START
    def __init__(self):    
        # Inicializa slots com float 0.0
        self.slots = [0.0, 0.0, 0.0, 0.0]
        self.change_area = 0.0
        
        # Variáveis para controle do fluxo de medição automática
        self.detected_volume = None 
        self.new_volume_ready = False
        
        print("Robotic Sorter initialized. Slots: [0.0, 0.0, 0.0, 0.0]\n")
        
    def start_messages(self):
        super().__init__('robotic_sorter')
        
        # Esperar o pedido de volume (Start do ciclo)
        self.msgReceiver = self.create_subscription(String, '/volume_request', self.start_callback, 10)
        self.volume = False
        
        # Receber medição do Lidar
        self.msgVolume = self.create_subscription(Float64MultiArray, '/volume_topic', self.volume_callback, 10)
        
        # Publicador para acionar o sistema de visão/lidar
        self.msgPublisher = self.create_publisher(String, '/string', 10)
        
        # Cria um tópico para publicar o acionamento da garra
        self.msgGarra = self.create_publisher(String, '/garra_command', 10)
        
        self.seq_msg= 0
        self.seq_msg_processed = 0
            
    def wait_for_start_signal(self):
        """
        Aguarda o comando 'measure' via tópico ou um ENTER manual.
        """
        self.volume = False 
        self.new_volume_ready = False 
        self.detected_volume = None
        
        self.get_logger().info("--- Waiting for 'measure' command (or Press ENTER)... ---")
        
        while (rclpy.ok() and (self.seq_msg_processed == self.seq_msg)):
            rclpy.spin_once(self, timeout_sec=0.1)
            
            # Checagem não bloqueante do Enter
            i, o, e = select.select([sys.stdin], [], [], 0)
            if (i):
                sys.stdin.readline()
                self.get_logger().info("Manual Override: Enter pressionado pelo usuário!")
                break 
        
        self.seq_msg_processed = self.seq_msg 
        CTRL_START = True
        self.get_logger().info("Start signal received.")

    def wait_for_volume_reading(self):
        """
        Bloqueia a execução até que um volume válido chegue no callback.
        """
        self.get_logger().info("--- Aguardando dados do LIDAR (/volume_topic)... ---")
        
        # Habilita a leitura no callback
        self.volume = True 
        
        while rclpy.ok() and not self.new_volume_ready:
            # Mantém o ROS rodando para processar o callback
            rclpy.spin_once(self, timeout_sec=0.1)
        
        # Desabilita leitura para evitar ruídos
        self.volume = False 
        self.new_volume_ready = False
        
        return self.detected_volume

    def start_callback(self, msg):
        if msg.data == "measure":
            self.seq_msg += 1
            self.get_logger().info("Recebido comando externo: Measure!")
        else:
            self.get_logger().info(f"Recebido comando: {msg.data}")
            
    def volume_callback(self, msg):
        # Só processa se estivermos esperando volume (self.volume = True)
        if self.volume:
            try:
                if len(msg.data) > 0:
                    raw_val = msg.data[0] # Pega o valor FLOAT direto
                    
                    self.get_logger().info(f"LIDAR Raw Float: {raw_val:.4f}")
                    
                    self.detected_volume = raw_val
                    self.new_volume_ready = True 
                else:
                    self.get_logger().warn("Recebido array de volume vazio.")
            except ValueError:
                self.get_logger().error("Valor de volume inválido recebido.")
            
    def get_current_state(self):
        # Formata para mostrar 2 casas decimais
        return f"Current Slots: {[round(x, 2) for x in self.slots]}"

    # --- Funções "Helpers" Internas ---
    
    def _get_new_box(self):
        return [POINT_MEASURE, POINT_TAKE_BOX, ACTION_GRIP]

    def _place_in_slot(self, slot_index):
        return [POINT_ADJUST, SLOT_POINTS[slot_index], ACTION_RELEASE]

    def _place_in_change_area(self):
        return [POINT_CHANGE_ABOVE, POINT_CHANGE_SLOT, ACTION_RELEASE]

    def _get_from_change_area(self):
        return [POINT_CHANGE_ABOVE, POINT_CHANGE_SLOT, ACTION_GRIP]

    def _move_box_between_slots(self, from_index, to_index):
        return [
            POINT_ADJUST, SLOT_POINTS[from_index], ACTION_GRIP, 
            POINT_ADJUST, SLOT_POINTS[to_index], ACTION_RELEASE
        ]

    # --- Função Pública Principal ---
    def add_box(self, new_box_size):
        # Atualizado para aceitar Float e Int
        if not isinstance(new_box_size, (int, float)) or new_box_size <= 0:
            print(f"  [ERROR: Invalid box size: {new_box_size}. Must be positive.]")
            return [POINT_ADJUST, POINT_MEASURE]

        print(f"--- Processing new box of size: {new_box_size:.4f} ---")
        movements = []
        movements.extend(self._get_new_box())

        insert_index = -1
        for i in range(len(self.slots)):
            # Compara com 0.0 (slot vazio)
            if self.slots[i] == 0.0:
                insert_index = i
                break
            # Comparação direta de floats
            if new_box_size < self.slots[i]:
                insert_index = i
                break
        
        # CASE 1: Slots full
        if insert_index == -1:
            print("  [Logic: Slots full/Box too big.]")
            movements.extend(self._place_in_change_area())
            return movements

        # CASE 2: Simple Insert
        if self.slots[insert_index] == 0.0:
            print(f"  [Logic: Simple insert at slot {insert_index + 1}]")
            movements.extend(self._place_in_slot(insert_index))
            self.slots[insert_index] = new_box_size
            movements.append(POINT_ADJUST)   
            movements.append(POINT_MEASURE)  
            return movements

        # CASE 3: Shuffle Insert
        print(f"  [Logic: Shuffle required at {insert_index + 1}]")
        if self.slots[3] != 0.0:
            print("  [Logic: ERROR! Cannot shuffle, last slot is full.]")
            movements.extend(self._place_in_change_area())
            return movements
        
        movements.extend(self._place_in_change_area())
        self.change_area = new_box_size

        last_occupied_index = -1
        for i in range(len(self.slots) - 1, -1, -1):
            if self.slots[i] != 0.0:
                last_occupied_index = i
                break

        for i in range(last_occupied_index, insert_index - 1, -1):
            movements.extend(self._move_box_between_slots(i, i + 1))
            self.slots[i + 1] = self.slots[i]
            self.slots[i] = 0.0

        movements.extend(self._get_from_change_area())
        self.change_area = 0.0

        movements.extend(self._place_in_slot(insert_index))
        self.slots[insert_index] = new_box_size
        
        movements.append(POINT_ADJUST)   
        movements.append(POINT_MEASURE)  
        
        return movements

# =============================================================================
# --- DEFINIÇÃO DOS PONTOS DO ROBÔ ---
# =============================================================================

ROBOT_POINTS_DATABASE = {
    "INITIAL_POSE": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    POINT_MEASURE: [12.610082, -22.007996, -36.182922, -30.354858, 89.204308, -0.461888], 
    POINT_TAKE_BOX: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 
    POINT_CHANGE_ABOVE: [-229.1447, -46.2188, -51.2931, 12.3037, 93.3664, -0.0255], 
    POINT_CHANGE_SLOT: [-234.0708, -98.9628, -41.4079, 47.0436, 93.8889, -0.0253],
    POINT_ADJUST: [-110.9599, -42.4403, -53.4256, 29.0344, 93.3654, -0.0255],
    POINT_SLOT_1: [-58.8243, -120.0554, -3.4159, 34.6894, 93.366, -0.0255],
    POINT_SLOT_2: [-85.42, -120.0253, -3.4125, 34.6895, 93.366, -0.0255],
    POINT_SLOT_3: [-109.8854, -120.0254, -3.4126, 34.6898, 93.366, -0.0255],
    POINT_SLOT_4: [-143.0147, -120.0254, -3.4126, 34.6898, 93.366, -0.0255],
}

# =============================================================================
# --- CLASSE DO CONTROLADOR ROS2 ---
# =============================================================================

class Controller_CR3(Node):
    def __init__(self):
        super().__init__('Controller_CR3') 
        self.get_logger().info('Conectando serviços Dobot...')
        self.client_pose = self.create_client(GetPose, '/dobot_bringup_v3/srv/GetPose')
        self.client_move = self.create_client(JointMovJ, '/dobot_bringup_v3/srv/JointMovJ')
        
    def getPose(self):
        req = GetPose.Request()  
        future = self.client_pose.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        resp = future.result()
        if hasattr(resp, 'pose') and resp.pose:
            pose_values = resp.pose.strip('{}').split(',')
            return [float(x) for x in pose_values]
        return None
        
    def inicialPose(self):       
        self.move_cr3(ROBOT_POINTS_DATABASE.get("INITIAL_POSE"))

    def move_cr3(self, dPose):
        if not dPose: return
        jmovj  = JointMovJ.Request()
        jmovj.j1, jmovj.j2, jmovj.j3, jmovj.j4, jmovj.j5, jmovj.j6 = dPose
        self.client_move.call_async(jmovj)

# =============================================================================
# --- FUNÇÃO DE EXECUÇÃO ---
# =============================================================================

def execute_move_sequence(moves_list, controller_node, points_db, test_mode, sorter_node):
    """
    Executa movimentos. Envia 'start' ao chegar no POINT_ADJUST.
    """
    if not moves_list: return

    print("  Executando sequência de movimentos...")
    for i, item in enumerate(moves_list):
        
        # --- Ações da Garra (Simuladas) ---
        if item == ACTION_GRIP:
            print(f"    {i+1}. [AÇÃO] LIGANDO GARRA")
            # aciona a garra via tópico
            garra_msg = String()
            garra_msg.data = "abrir"
            sorter_node.msgGarra.publish(garra_msg)
            
            time.sleep(1.0)
            continue
        elif item == ACTION_RELEASE:
            print(f"    {i+1}. [AÇÃO] DESLIGANDO GARRA")
            # libera a garra via tópico
            garra_msg = String()
            garra_msg.data = "fechar"
            sorter_node.msgGarra.publish(garra_msg)
            
            time.sleep(1.0)
            continue
        
        # --- Movimento do Robô ---
        target_pose = points_db.get(item)
        if not target_pose: continue

        if test_mode:
            print(f"    {i+1}. [TESTE] Indo para: {item}")
            time.sleep(0.5)
        else:
            controller_node.get_logger().info(f"Mover: {item}")
            controller_node.move_cr3(target_pose)
            time.sleep(2.5) # Aguarda movimento
            
        # --- LÓGICA DE TRIGGER "START" ---
        # Assim que chegar no POINT_ADJUST (garantindo que já saiu da mesa de medição)
        if item == POINT_ADJUST:
            print("    >>> Chegou em POINT_ADJUST. Enviando trigger 'start' para o sensor...")
            start_msg = String()
            start_msg.data = "start"
            sorter_node.msgPublisher.publish(start_msg)

    print("="*40)


# =============================================================================
# --- MAIN ---
# =============================================================================

def main(args=None):
    controller_node = None
    connect_to_robot = False
    
    try:
        choice = input("Deseja conectar ao robô? (s/n): ").strip().lower()
        connect_to_robot = (choice == 's' or choice == 'sim')
        if not connect_to_robot: print("\n*** MODO SIMULAÇÃO ***\n")
            
    except KeyboardInterrupt:
        return

    # --- Inicialização ---
    if connect_to_robot:
        print("Iniciando ROS2...")
        rclpy.init(args=args)
        controller_node = Controller_CR3()
        controller_node.inicialPose()
        
        try:
            input("Enter quando atingir pose inicial...")
            print(">>> Indo para Posição de Medição...")
            controller_node.move_cr3(ROBOT_POINTS_DATABASE.get(POINT_MEASURE))
            time.sleep(3) 
        except KeyboardInterrupt:
            controller_node.destroy_node()
            rclpy.shutdown()
            return
    
    if not rclpy.ok(): rclpy.init(args=args)
    sorter = RoboticSorter()
    sorter.start_messages() 

    # --- Loop Principal ---
    try:
        while True:
            print(f"\nEstado Atual: {sorter.get_current_state()}")
            
            # 1. Espera sinal para começar o ciclo (Enter ou tópico externo)
            sorter.wait_for_start_signal()
            
            # [REMOVIDO] O trigger 'start' foi movido para dentro de execute_move_sequence
            
            # 2. Aguarda a medição
            # AVISO: Se o seu LiDAR precisa do trigger 'start' para enviar a PRIMEIRA medição,
            # o código vai parar aqui na primeira vez. Assume-se que a medição já está disponível
            # ou que o sensor envia continuamente.
            box_size = sorter.wait_for_volume_reading()
            
            if box_size is None:
                print("Erro na leitura ou interrupção.")
                continue

            # 3. Calcula Movimentos
            moves = sorter.add_box(box_size)
            
            # 4. Executa e dispara o trigger no POINT_ADJUST
            execute_move_sequence(
                moves_list=moves, 
                controller_node=controller_node, 
                points_db=ROBOT_POINTS_DATABASE, 
                test_mode=not connect_to_robot,
                sorter_node=sorter # Passamos o nó para poder publicar o start
            )

    except KeyboardInterrupt:
        print("\nPrograma interrompido.")

if __name__ == '__main__':
    main()