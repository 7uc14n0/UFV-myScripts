#!/usr/bin/env python3

# Inclusão de bibliotecas
import time 
import math 
import copy 
import rclpy 
from RoboticSorter import RoboticSorter 
from Controller_CR3 import Controller_CR3, execute_move_sequence
import csv
from datetime import datetime
import os


# Importa as constantes
from constants import (
    ROBOT_POINTS_DATABASE, 
    POINT_MEASURE, 
    POINT_MEASURE_CARTESIAN, 
    POINT_TAKE_BOX, 
    CAMERA_ROTATION_OFFSET,
    SLOT_POINTS, 
    POINT_CHANGE_SLOT 
)

# --- CONFIGURAÇÃO DE ESCALA E CALIBRAÇÃO ---

LIDAR_SCALE_FACTOR = 1000.0 
Z_OFFSET_SAFETY = 65.0
X_OFFSET_FIXED = 100.0 
Y_OFFSET_FIXED = 20.0

# --- CALIBRAÇÃO DE ALTURA ---
# Leitura do LiDAR para a caixa padrão de 10cm
LIDAR_Z_REFERENCE_10CM = 0.26738 

# --- FATORES DE CORREÇÃO INDIVIDUAIS ---

# Fator para SUBIDA (Quando a caixa é MAIOR que 10cm)
# Se estiver subindo demais na caixa grande, diminua para 1.0 ou 0.9
# Se estiver batendo na caixa grande, aumente para 1.1 ou 1.2
CORRECTION_FACTOR_UP = 1

# Fator para DESCIDA (Quando a caixa é MENOR que 10cm)
# Se não estiver descendo o suficiente na caixa pequena, aumente para 1.2 ou 1.3
CORRECTION_FACTOR_DOWN = 1.25   

def apply_z_offset(db_original, offset_z_mm):
    """
    Cria uma cópia do banco de dados de pontos e aplica o deslocamento Z
    apenas nos pontos CARTESIANOS (Slots e Change Slot).
    """
    db_new = copy.deepcopy(db_original)
    
    # REMOVIDO POINT_MEASURE DAQUI
    pontos_para_ajustar = SLOT_POINTS + [POINT_CHANGE_SLOT]
    
    for nome_ponto in pontos_para_ajustar:
        if nome_ponto in db_new:
            original_pose = db_new[nome_ponto]
            # Soma o offset ao Z
            original_pose[2] += offset_z_mm
            
            # Trava de segurança
            LIMITE_INFERIOR_Z = -235.0 
            if original_pose[2] < LIMITE_INFERIOR_Z: 
                print(f"AVISO: Ponto {nome_ponto} atingiu limite inferior de Z!")
                original_pose[2] = LIMITE_INFERIOR_Z
                
    return db_new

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
            controller_node.move_joints(ROBOT_POINTS_DATABASE.get(POINT_MEASURE))
            time.sleep(3) 
        except KeyboardInterrupt:
            controller_node.destroy_node()
            rclpy.shutdown()
            return
    
    if not rclpy.ok(): rclpy.init(args=args)
    sorter = RoboticSorter()
    sorter.start_messages() 
    
    #gravação de dados (opcional)
    LOG_FILE = "log_robot_sorter_11_Alone.csv"

    if not os.path.exists(LOG_FILE):
        with open(LOG_FILE, mode="w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "timestamp",
                "volume",
                "offset_x","offset_y","offset_z",

                "take_x","take_y","take_z",
                "take_rx","take_ry","take_rz",

                "slot1_x","slot1_y","slot1_z","slot1_rx","slot1_ry","slot1_rz",
                "slot2_x","slot2_y","slot2_z","slot2_rx","slot2_ry","slot2_rz",
                "slot3_x","slot3_y","slot3_z","slot3_rx","slot3_ry","slot3_rz",
                "slot4_x","slot4_y","slot4_z","slot4_rx","slot4_ry","slot4_rz",

                "slot1_volume","slot2_volume","slot3_volume","slot4_volume",
                "change_area_height"
            ])



    # --- Loop Principal ---
    try:
        while True:
            print(f"\nEstado Atual: {sorter.get_current_state()}")
            sorter.wait_for_start_signal()
            box_size, offsets = sorter.wait_for_volume_reading()
            
            if box_size is None or offsets is None:
                print("Erro na leitura ou interrupção.")
                continue

            print(f"Dados Lidar (Raw): {offsets}")
            
            # ---------------------------------------------------------
            # 1. CÁLCULO DO DELTA Z COM FATORES SEPARADOS
            # ---------------------------------------------------------
            lidar_z_atual = offsets[2]
            
            # Diferença crua em milímetros
            # Positivo = Caixa Alta (Precisa Subir)
            # Negativo = Caixa Baixa (Precisa Descer)
            raw_diff_mm = (LIDAR_Z_REFERENCE_10CM - lidar_z_atual) * 1000.0
            
            delta_z_mm = 0.0
            
            # Aplica o fator correto dependendo da direção
            if raw_diff_mm > 0:
                # Caso SUBIDA (Caixa Grande)
                delta_z_mm = raw_diff_mm * CORRECTION_FACTOR_UP
                print(f"   Direção: SUBIDA (Fator: {CORRECTION_FACTOR_UP})")
            else:
                # Caso DESCIDA (Caixa Pequena)
                delta_z_mm = raw_diff_mm * CORRECTION_FACTOR_DOWN
                print(f"   Direção: DESCIDA (Fator: {CORRECTION_FACTOR_DOWN})")
            
            print(f"--- Ajuste de Altura Variável ---")
            print(f"   Z Ref (10cm): {LIDAR_Z_REFERENCE_10CM:.4f}")
            print(f"   Z Atual: {lidar_z_atual:.4f}")
            print(f"   Diff Raw: {raw_diff_mm:.2f} mm")
            print(f"   Delta Z Final: {delta_z_mm:.2f} mm")

            # 2. CRIA UM NOVO DB TEMPORÁRIO (Slots ajustados)
            current_points_db = apply_z_offset(ROBOT_POINTS_DATABASE, delta_z_mm)

            # ---------------------------------------------------------
            # 3. CÁLCULO DO TAKE BOX
            # ---------------------------------------------------------
            curr_x = POINT_MEASURE_CARTESIAN[0]
            curr_y = POINT_MEASURE_CARTESIAN[1]
            curr_z = POINT_MEASURE_CARTESIAN[2]
            
            lidar_x = offsets[0] * LIDAR_SCALE_FACTOR
            lidar_y = -1 * offsets[1] * LIDAR_SCALE_FACTOR 
            
            # Rotação X/Y
            theta = math.radians(CAMERA_ROTATION_OFFSET)
            delta_x_base = (lidar_x * math.cos(theta)) - (lidar_y * math.sin(theta))
            delta_y_base = (lidar_x * math.sin(theta)) + (lidar_y * math.cos(theta))
            
            # Cálculo de Z do TAKE BOX usando a lógica corrigida
            z_base_10cm = (curr_z - (LIDAR_Z_REFERENCE_10CM * 1000.0)) + Z_OFFSET_SAFETY
            new_z = z_base_10cm + delta_z_mm
            
            new_x = curr_x + delta_x_base + X_OFFSET_FIXED
            new_y = curr_y + delta_y_base + Y_OFFSET_FIXED
            
            if new_z < 5.0: new_z = 5.0
            
            calculated_pose = [new_x, new_y, new_z, POINT_MEASURE_CARTESIAN[3], POINT_MEASURE_CARTESIAN[4], POINT_MEASURE_CARTESIAN[5]]
            
            print(f"--- Relatório de Cálculo ---")
            print(f"   Alvo Final (Take Box): {calculated_pose}")
            
            current_points_db[POINT_TAKE_BOX] = calculated_pose
            
            take_x, take_y, take_z, take_rx, take_ry, take_rz = calculated_pose
            
            # ---------------------------------------------
            moves = sorter.add_box(box_size)
            
            #gravação de dados
            print("Gravando dados no log...")
            timestamp = datetime.now().isoformat()
            
            slot_poses = []
            for slot_name in SLOT_POINTS:
                pose = current_points_db[slot_name]
                slot_poses.append(pose)  # [x, y, z, rx, ry, rz]


            with open(LOG_FILE, mode="a", newline="") as f:
                writer = csv.writer(f)
                writer.writerow([
                    timestamp,
                    box_size,
                    offsets[0], offsets[1], offsets[2],

                    take_x, take_y, take_z,
                    take_rx, take_ry, take_rz,

                    slot_poses[0][0], slot_poses[0][1], slot_poses[0][2],
                    slot_poses[0][3], slot_poses[0][4], slot_poses[0][5],

                    slot_poses[1][0], slot_poses[1][1], slot_poses[1][2],
                    slot_poses[1][3], slot_poses[1][4], slot_poses[1][5],

                    slot_poses[2][0], slot_poses[2][1], slot_poses[2][2],
                    slot_poses[2][3], slot_poses[2][4], slot_poses[2][5],

                    slot_poses[3][0], slot_poses[3][1], slot_poses[3][2],
                    slot_poses[3][3], slot_poses[3][4], slot_poses[3][5],

                    sorter.slots[0],
                    sorter.slots[1],
                    sorter.slots[2],
                    sorter.slots[3],
                    sorter.change_height if hasattr(sorter, "change_height") else 0.0
                ])

            
            execute_move_sequence(
                moves_list=moves, 
                controller_node=controller_node, 
                points_db=current_points_db, 
                test_mode=not connect_to_robot,
                sorter_node=sorter 
            )

    except KeyboardInterrupt:
        print("\nPrograma interrompido.")

if __name__ == '__main__':
    main()