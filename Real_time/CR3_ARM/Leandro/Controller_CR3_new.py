import time 
import math
import rclpy 
from rclpy.node import Node 
from dobot_msgs_v3.srv import GetPose, GetAngle 
# ADICIONADO MovL
from dobot_msgs_v3.srv import JointMovJ, MovJ, MovL 
from std_msgs.msg import String

from constants import (
    ROBOT_POINTS_DATABASE, 
    ACTION_GRIP, 
    ACTION_RELEASE, 
    POINT_ADJUST, 
    POINT_TAKE_BOX, 
    SLOT_POINTS, 
    POINT_CHANGE_SLOT 
)

class Controller_CR3(Node):
    def __init__(self):
        super().__init__('Controller_CR3') 
        self.get_logger().info('Conectando serviços Dobot...')
        
        self.client_pose = self.create_client(GetPose, '/dobot_bringup_v3/srv/GetPose')
        self.client_angle = self.create_client(GetAngle, '/dobot_bringup_v3/srv/GetAngle')
        self.client_move_joint = self.create_client(JointMovJ, '/dobot_bringup_v3/srv/JointMovJ')
        self.client_move_cartesian = self.create_client(MovJ, '/dobot_bringup_v3/srv/MovJ')
        # NOVO CLIENTE LINEAR
        self.client_move_linear = self.create_client(MovL, '/dobot_bringup_v3/srv/MovL')
        
        # ... (wait_for_service dos outros) ...
        # Espera serviço MovL (geralmente sobe junto com os outros)
        
        self.get_logger().info('Controlador CR3 Pronto!')
        
    # ... (GetPose, GetAngle, inicialPose iguais) ...

    def move_joints(self, dPose):
        if not dPose: return
        req  = JointMovJ.Request()
        req.j1, req.j2, req.j3, req.j4, req.j5, req.j6 = dPose
        self.client_move_joint.call_async(req)

    def move_cartesian(self, dPose):
        if not dPose: return
        req = MovJ.Request()
        req.x, req.y, req.z = dPose[0], dPose[1], dPose[2]
        req.rx, req.ry, req.rz = dPose[3], dPose[4], dPose[5]
        self.client_move_cartesian.call_async(req)

    # NOVA FUNÇÃO LINEAR
    def move_linear(self, dPose):
        if not dPose: return
        req = MovL.Request()
        req.x, req.y, req.z = dPose[0], dPose[1], dPose[2]
        req.rx, req.ry, req.rz = dPose[3], dPose[4], dPose[5]
        self.client_move_linear.call_async(req)

    def wait_for_arrival(self, target_vector, is_joint=True, tolerance=2.0, timeout=15.0):
        # ... (seu código atual de wait) ...
        start_time = time.time()
        while (time.time() - start_time) < timeout:
            current = self.getAngle() if is_joint else self.getPose()
            if not current: continue
            all_good = True
            for i in range(len(target_vector)):
                diff = abs(current[i] - target_vector[i])
                if diff > tolerance:
                    all_good = False
                    break
            if all_good: return True
            time.sleep(0.1)
        self.get_logger().warn("TIMEOUT: Robô não confirmou chegada.")
        return False

def execute_move_sequence(moves_list, controller_node, points_db, test_mode, sorter_node):
    if not moves_list: return

    print("  Executando sequência de movimentos...")
    for i, item in enumerate(moves_list):
        # ... (Ações de Garra iguais) ...
        if item == ACTION_GRIP:
            # ...
            pass
        elif item == ACTION_RELEASE:
            # ...
            pass
        
        else: # Movimentos
            target_pose = points_db.get(item)
            if not target_pose: continue

            if test_mode:
                print(f"    {i+1}. [TESTE] Indo para: {item}")
                time.sleep(0.5)
            else:
                controller_node.get_logger().info(f"Mover para: {item}")
                
                # --- ALTERAÇÃO PRINCIPAL AQUI ---
                
                # Se for PEGAR CAIXA ou IR PARA SLOT: Use MovL (Linear)
                # Isso impede voltas estranhas pois força linha reta
                if item == POINT_TAKE_BOX or item in SLOT_POINTS or item == POINT_CHANGE_SLOT:
                    
                    # USE MOVE_LINEAR EM VEZ DE CARTESIAN/MOVJ
                    controller_node.move_linear(target_pose)
                    controller_node.wait_for_arrival(target_pose, is_joint=False, tolerance=5.0)
                    
                else:
                    # Para movimentos grandes no ar (Adjust, Measure), use Juntas
                    # Juntas é mais seguro para grandes distâncias pois não sofre singularidade
                    controller_node.move_joints(target_pose)
                    controller_node.wait_for_arrival(target_pose, is_joint=True, tolerance=2.0)
            
            if item == POINT_ADJUST:
                # ...
                pass