#!/usr/bin/env python3

# Inclusão de bibliotecas
import time 
import math 
import rclpy 
from RoboticSorter import RoboticSorter 
from Controller_CR3 import Controller_CR3, execute_move_sequence

# Importa as novas constantes separadas
from constants import (
    ROBOT_POINTS_DATABASE, 
    POINT_MEASURE, 
    POINT_MEASURE_CARTESIAN, 
    POINT_TAKE_BOX, 
    CAMERA_ROTATION_OFFSET,      # Ângulo fixo de montagem
    OBJECT_GRIP_CORRECTION   # Ângulo variavel do objeto
)

# --- CONFIGURAÇÃO DE ESCALA E CALIBRAÇÃO ---

# Escala do Lidar
LIDAR_SCALE_FACTOR = 1000.0 

# COMPENSAÇÃO DE ALTURA (Calibração Z)
Z_OFFSET_SAFETY = 65.0

# COMPENSAÇÃO HORIZONTAL (Calibração X)
X_OFFSET_FIXED = 100.0 

# COMPENSAÇÃO LATERAL (Calibração Y)
Y_OFFSET_FIXED = 20.0

def normalize_angle(angle):
    """
    Normaliza o ângulo para ficar entre -180 e +180 graus.
    Evita erros de limite de junta no robô.
    """
    while angle > 180:
        angle -= 360
    while angle < -180:
        angle += 360
    return angle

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

    # --- Loop Principal ---
    try:
        while True:
            print(f"\nEstado Atual: {sorter.get_current_state()}")
            
            # 1. Espera sinal para começar
            sorter.wait_for_start_signal()
            
            # 2. Aguarda a medição
            box_size, offsets = sorter.wait_for_volume_reading()
            
            if box_size is None or offsets is None:
                print("Erro na leitura ou interrupção.")
                continue

            # --- CÁLCULO DA NOVA COORDENADA (LÓGICA CORRIGIDA) ---
            print(f"Dados Lidar (Raw): {offsets}")
            
            # 1. Coordenadas Atuais do Robô (Onde a câmera está)
            curr_x = POINT_MEASURE_CARTESIAN[0]
            curr_y = POINT_MEASURE_CARTESIAN[1]
            curr_z = POINT_MEASURE_CARTESIAN[2]
            curr_rz_deg = POINT_MEASURE_CARTESIAN[5] 
            
            # 2. Dados do Lidar convertidos para mm
            lidar_x = offsets[0] * LIDAR_SCALE_FACTOR
            lidar_y = -1 * offsets[1] * LIDAR_SCALE_FACTOR 
            lidar_z = offsets[2] * LIDAR_SCALE_FACTOR 
            
            # ---------------------------------------------------------
            # PARTE A: CÁLCULO DE POSIÇÃO (X, Y)
            # Usa APENAS o ângulo de montagem da câmera (Fixo).
            # Ignora a rotação da caixa para não distorcer X/Y.
            # ---------------------------------------------------------
            
            # Ângulo para transformar Lidar -> Base
            theta_mount = math.radians(curr_rz_deg + CAMERA_MOUNT_ANGLE)
            
            # Rotação de vetores 2D (Standard)
            delta_x_base = (lidar_x * math.cos(theta_mount)) - (lidar_y * math.sin(theta_mount))
            delta_y_base = (lidar_x * math.sin(theta_mount)) + (lidar_y * math.cos(theta_mount))
            
            # Soma Final (Translação + Offsets Fixos)
            new_x = curr_x + delta_x_base + X_OFFSET_FIXED
            new_y = curr_y + delta_y_base + Y_OFFSET_FIXED
            new_z = (curr_z - lidar_z) + Z_OFFSET_SAFETY
            
            # Trava de segurança Z
            ALTURA_MINIMA_SEGURANCA = 5.0
            if new_z < ALTURA_MINIMA_SEGURANCA:
                print(f"AVISO: Z calculado ({new_z:.2f}) muito baixo! Limitando a {ALTURA_MINIMA_SEGURANCA}mm.")
                new_z = ALTURA_MINIMA_SEGURANCA
            
            # ---------------------------------------------------------
            # PARTE B: CÁLCULO DE ROTAÇÃO (Rz)
            # Usa o ângulo de detecção da caixa (121 graus).
            # Afeta apenas a orientação da pinça.
            # ---------------------------------------------------------
            
            # Ângulo base da mão + Correção da caixa (121)
            raw_target_angle = curr_rz_deg + OBJECT_GRIP_CORRECTION
            
            # Normaliza para [-180, 180]
            new_rz = normalize_angle(raw_target_angle)
            
            # Mantém Rx e Ry originais (vertical)
            new_rx = POINT_MEASURE_CARTESIAN[3]
            new_ry = POINT_MEASURE_CARTESIAN[4]
            
            calculated_pose = [new_x, new_y, new_z, new_rx, new_ry, new_rz]
            
            print(f"--- Relatório de Cálculo ---")
            print(f"   Delta X Base (Posição): {delta_x_base:.2f}")
            print(f"   Delta Y Base (Posição): {delta_y_base:.2f}")
            print(f"   Rotação da Garra (Calculada): {raw_target_angle:.2f} -> Norm: {new_rz:.2f}")
            print(f"   Alvo Final: {calculated_pose}")
            
            # ATUALIZA O DATABASE
            ROBOT_POINTS_DATABASE[POINT_TAKE_BOX] = calculated_pose
            
            # ---------------------------------------------

            # 3. Calcula Movimentos
            moves = sorter.add_box(box_size)
            
            # 4. Executa
            execute_move_sequence(
                moves_list=moves, 
                controller_node=controller_node, 
                points_db=ROBOT_POINTS_DATABASE, 
                test_mode=not connect_to_robot,
                sorter_node=sorter 
            )

    except KeyboardInterrupt:
        print("\nPrograma interrompido.")

if __name__ == '__main__':
    main()