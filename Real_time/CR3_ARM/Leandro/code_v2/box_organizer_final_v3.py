#!/usr/bin/env python3

# Inclusão de bibliotecas
import time 
import math 
import copy 
import rclpy 
from RoboticSorter_v3 import RoboticSorter 
from Controller_CR3_v2 import Controller_CR3, execute_move_sequence

# Importa as constantes
from constants_v2 import (
    ROBOT_POINTS_DATABASE, 
    POINT_MEASURE, 
    POINT_MEASURE_CARTESIAN, 
    POINT_TAKE_BOX, 
    CAMERA_ROTATION_OFFSET,
    SLOT_POINTS, 
    POINT_CHANGE_SLOT,
    POINT_ADJUST
)

# --- CONFIGURAÇÃO DE ESCALA E CALIBRAÇÃO ---

LIDAR_SCALE_FACTOR = 1000.0 
#Z_OFFSET_SAFETY = 65.0
X_OFFSET_FIXED = 100.0 
Y_OFFSET_FIXED = 20.0
DROP_MARGIN_MM = 4.0
#HEIGHT_GAIN = 1.8      # a  (ajustar)
#HEIGHT_OFFSET = 20.0    # b  (ajustar)


# --- CALIBRAÇÃO DE ALTURA ---
#LIDAR_Z_REFERENCE_10CM = 0.26738 

# --- FATORES DE CORREÇÃO ---
# CORRECTION_FACTOR_UP = 1
# CORRECTION_FACTOR_DOWN = 1.25 

def apply_z_offset(db_original, offset_z_mm):
    """
    Aplica deslocamento Z apenas nos pontos CARTESIANOS (slots e change slot).
    """
    db_new = copy.deepcopy(db_original)
    
    pontos_para_ajustar = SLOT_POINTS + [POINT_CHANGE_SLOT]
    
    for nome_ponto in pontos_para_ajustar:
        if nome_ponto in db_new:
            original_pose = db_new[nome_ponto]
            original_pose[2] += offset_z_mm
            
            LIMITE_INFERIOR_Z = -235.0 
            if original_pose[2] < LIMITE_INFERIOR_Z: 
                print(f"[WARN] {nome_ponto} atingiu limite inferior de Z!")
                original_pose[2] = LIMITE_INFERIOR_Z
                
    return db_new

def main(args=None):
    controller_node = None
    connect_to_robot = False
    
    try:
        choice = input("Deseja conectar ao robô? (s/n): ").strip().lower()
        connect_to_robot = (choice == 's' or choice == 'sim')
        if not connect_to_robot:
            print("\n*** MODO SIMULAÇÃO ***\n")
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
    
    if not rclpy.ok():
        rclpy.init(args=args)

    sorter = RoboticSorter()
    sorter.start_messages() 

    # --- Loop Principal ---
    try:
        while True:
            print(f"\nEstado Atual: {sorter.get_current_state()}")
            sorter.wait_for_start_signal()
            box_size, offsets = sorter.wait_for_volume_reading()
            
            if box_size is None or offsets is None:
                print("[ERRO] Leitura inválida.")
                continue

            print(f"[LIDAR] Offsets brutos: {offsets}")

            # ---------------------------------------------------------
            # 1. CÁLCULO DO DELTA Z
            # ---------------------------------------------------------
            # lidar_z_atual = offsets[2]
            # raw_diff_mm = (LIDAR_Z_REFERENCE_10CM - lidar_z_atual) * 1000.0
            
            # if raw_diff_mm > 0:
            #     delta_z_mm = raw_diff_mm * CORRECTION_FACTOR_UP
            #     print("[Z] Caixa maior → SUBINDO")
            # else:
            #     delta_z_mm = raw_diff_mm * CORRECTION_FACTOR_DOWN
            #     print("[Z] Caixa menor → DESCENDO")
            
            # print(f"[Z] Delta final: {delta_z_mm:.2f} mm")
            #raw_diff_mm = (LIDAR_Z_REFERENCE_10CM - offsets[2]) * 1000.0

            #box_height_mm = HEIGHT_GAIN * raw_diff_mm + HEIGHT_OFFSET

            # BOX_HEIGHT_MIN_MM = 20.0     # menor caixa possível
            # BOX_HEIGHT_MAX_MM = 200.0    # maior caixa possível

            # box_height_mm = max(
            #     BOX_HEIGHT_MIN_MM,
            #     min(box_height_mm, BOX_HEIGHT_MAX_MM)
            # )
            
            # ---------------------------------------------------------
            # 2. BANCO DE PONTOS ATUALIZADO (### FIX)
            # ---------------------------------------------------------
            #current_points_db = apply_z_offset(ROBOT_POINTS_DATABASE, delta_z_mm)
            current_points_db = copy.deepcopy(ROBOT_POINTS_DATABASE)

            # ---------------------------------------------------------
            # 3. CÁLCULO DO TAKE_BOX (### FIX)
            # ---------------------------------------------------------
            curr_x, curr_y, curr_z = POINT_MEASURE_CARTESIAN[:3]
            
            lidar_x = offsets[0] * LIDAR_SCALE_FACTOR
            lidar_y = -offsets[1] * LIDAR_SCALE_FACTOR
            
            theta = math.radians(CAMERA_ROTATION_OFFSET)
            delta_x = lidar_x * math.cos(theta) - lidar_y * math.sin(theta)
            delta_y = lidar_x * math.sin(theta) + lidar_y * math.cos(theta)
            
            #z_base_10cm = (curr_z - (LIDAR_Z_REFERENCE_10CM * 1000.0)) + Z_OFFSET_SAFETY
            #new_z = z_base_10cm + delta_z_mm
            PLATFORM_HEIGHT_MM = 400.0      # sua plataforma
            SENSOR_HEIGHT_MM = 350.0        # sensor → plataforma
            GRIPPER_OFFSET_MM = 80.0        # garra → flange

            lidar_distance_mm = offsets[2] * 1000.0
            box_height_mm = SENSOR_HEIGHT_MM - lidar_distance_mm
            box_height_mm = max(50.0, min(box_height_mm, 200.0))

            z_box_top = PLATFORM_HEIGHT_MM + box_height_mm
            new_z = z_box_top + GRIPPER_OFFSET_MM
          
            print(
                f"[HEIGHT_CALIB] off_z={offsets[2]:.3f} m | "
                f"altura_calc={box_height_mm:.2f} mm"
            )

            
            if new_z < 5.0:
                new_z = 5.0
            
            new_x = curr_x + delta_x + X_OFFSET_FIXED
            new_y = curr_y + delta_y + Y_OFFSET_FIXED
            
            calculated_pose = [
                new_x, new_y, new_z,
                POINT_MEASURE_CARTESIAN[3],
                POINT_MEASURE_CARTESIAN[4],
                POINT_MEASURE_CARTESIAN[5]
            ]

            # 🔴 FIX CRÍTICO
            current_points_db[POINT_TAKE_BOX] = calculated_pose

            print("=== TAKE_BOX CALCULADO ===")
            print(f"Pose: {calculated_pose}")
            
            # Altura real da caixa (em mm)
            #box_height_mm = abs(delta_z_mm)
            
            #print(f"[HEIGHT] Altura estimada da caixa: {box_height_mm:.2f} mm")
            sorter.current_box_height = box_height_mm
            
            print(f"[HEIGHT_STATE] Slot heights antes do cálculo: {sorter.slot_heights}")


            # ---------------------------------------------------------
            # 4. GERA MOVIMENTOS
            # ---------------------------------------------------------
            moves = sorter.add_box(box_size)

            print("=== SEQUÊNCIA GERADA ===")
            for m in moves:
                print(f"  -> {m}")
            
            # Logs de debug para alturas dos slots
            print(f"[SLOTS] Alturas acumuladas antes do ajuste: {sorter.slot_heights}")
            
            # Ajustes no banco de slots (ALTURA)
            Z_ADJUST = current_points_db[POINT_ADJUST][2]
            print(f"[SLOTS] Z_ADJUST (referência): {Z_ADJUST:.2f} mm")

            for i, slot_name in enumerate(SLOT_POINTS):
                height_in_slot = sorter.slot_heights[i]
                new_z = Z_ADJUST - box_height_mm - DROP_MARGIN_MM
                
                print(
                    f"[SLOT {i+1}] "
                    f"altura_slot={height_in_slot:.2f} mm | "
                    f"altura_caixa={box_height_mm:.2f} mm | "
                    f"Z_final={new_z:.2f} mm"
                )

                # Proteção
                if new_z < -235.0:
                    new_z = -235.0

                current_points_db[slot_name][2] = new_z

            # Ajuste no banco da área de troca (ALTURA)
            if sorter.change_height > 0.0:
                new_z_change = Z_ADJUST - sorter.change_height - DROP_MARGIN_MM
                current_points_db[POINT_CHANGE_SLOT][2] = new_z_change
    
                print(
                        f"[CHANGE_SLOT] "
                        f"altura_caixa={sorter.change_height:.2f} mm | "
                        f"Z_final={new_z_change:.2f} mm"
                    )

            # ---------------------------------------------------------
            # 5. EXECUÇÃO (SIMULAÇÃO OU REAL)
            # ---------------------------------------------------------
            execute_move_sequence(
                moves_list=moves, 
                controller_node=controller_node, 
                points_db=current_points_db,     # ← GARANTIA
                test_mode=not connect_to_robot,  # ← SIMULAÇÃO PRESERVADA
                sorter_node=sorter 
            )
            print(f"[HEIGHT_STATE] Slot heights após execução: {sorter.slot_heights}")


    except KeyboardInterrupt:
        print("\nPrograma interrompido.")

if __name__ == '__main__':
    main()
