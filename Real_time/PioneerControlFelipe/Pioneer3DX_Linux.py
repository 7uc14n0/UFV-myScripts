import time
import numpy as np
import subprocess
import psutil
import os
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as R
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import platform
from geometry_msgs.msg import PoseStamped

class pPos():
    def __init__(self):
        self.X = np.array([0, 0, 0.13879, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1)
        self.Xd = np.array([0, 0, 0.13879, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1)
        self.Xtil = np.zeros((12, 1))
        self.Xa = np.zeros((12, 1))
        self.Xda = np.zeros((12, 1))

class pPar():
    def __init__(self):
        self.model = "P3DX"
        self.a = 0.15
        self.Ts = 0.1
        self.g = 9.8
        self.m = 0.429
        self.alpha = 0
        self.theta = np.array([0.5338, 0.2168, -0.0134, 0.9560, -0.0843, 1.0590]).reshape(-1, 1)

class pSC():
    def __init__(self):
        self.U = np.zeros((2, 1))
        self.Ud = np.zeros((2, 1))

class pFlag():
    def __init__(self):
        self.Connected = 0
        self.JoyON = 0
        self.GPS = 0
        self.EmergencyStop = 0
        self.Opened = 0
        self.Scene = 0
        self.Mode = None

class Pioneer3DX():
    RosInitialized = False
    
    def __init__(self, idx=""):
        self.idx = str(idx)
        self.namespace = f"/robot{self.idx}" if self.idx != "" else ""
        self.node_name = f"pioneer_controller_{self.idx}" if self.idx != "" else "pioneer_controller"

        self.sim = None
        self.client = None
        self.pPos = pPos()
        self.pPar = pPar()
        self.pSC = pSC()
        self.pFlag = pFlag()
    
    def rosInit(self):
        if not rclpy.ok():
            if not Pioneer3DX.RosInitialized:
                rclpy.init()
                Pioneer3DX.RosInitialized = True
                print("[INIT] ROS 2 inicializado")
            else:
                raise RuntimeError("Flag indica inicialização, mas rclpy.ok() == False")

        try:
            self.node = rclpy.create_node(self.node_name, namespace=self.namespace)
            self.cmd_pub = self.node.create_publisher(Twist, f'{self.namespace}/cmd_vel', 10)
            self.odom_sub = self.node.create_subscription(
                                                            PoseStamped,
                                                            f'{self.namespace}/pose',  # <-- o tópico correto
                                                            self.pose_callback,  # novo callback que você deve criar abaixo
                                                            10
                                                        )

            self.lock = threading.Lock()
            self.ros_thread = threading.Thread(target=self.start_ros_spin, daemon=True)
            self.ros_thread.start()

            self.pFlag.Connected = 1
            print(f"[SUCCESS] Conectado ao robô via ROS: {self.node_name}")
        except Exception as e:
            print(f"[WARNING] Falha ao iniciar ROS: {e}")
            self.pFlag.Connected = 0
    
    def start_ros_spin(self):
        try:
            rclpy.spin(self.node)
        except Exception as e:
            print(f"[ERROR] Falha no spin do ROS: {e}")
    
    def pose_callback(self, msg):
        with self.lock:
            position = msg.pose.position
            orientation = msg.pose.orientation
            quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
            r = R.from_quat(quaternion)
            euler = r.as_euler('xyz', degrees=False)

            self.pPos.X[0:6] = np.array([
                position.x,
                position.y,
                0.13879,
                euler[0],
                euler[1],
                euler[2]
            ]).reshape((6, 1))

    def rConnect(self, mode = "R"):
        valid_modes = ["R", "S", "RS"]
        if mode not in valid_modes:
            raise RuntimeError(f"[Erro] Modo '{mode}' inválido. Modos aceitos: {valid_modes}")

        self.pFlag.Mode = mode
        if self.pFlag.Mode not in ["S"]:
            self.rosInit()

        if self.pFlag.Mode not in ["R"]:
            for proc in psutil.process_iter(['name']):
                if proc.info['name'] and 'coppeliasim' in proc.info['name'].lower():
                    self.pFlag.Opened = 1

            if self.pFlag.Opened == 0:
                if platform.system() == "Linux":
                    try:
                        subprocess.Popen([
                            "coppeliaSim"  # ou forneça o caminho absoluto
                        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    except FileNotFoundError:
                        print("[ERROR] CoppeliaSim não encontrado. Verifique o PATH ou caminho absoluto.")
                else:
                    print("[INFO] Sistema operacional não suportado para abrir CoppeliaSim automaticamente.")
                self.pFlag.Opened = 1

            for attempt in range(20):
                try:
                    self.client = RemoteAPIClient()
                    self.sim = self.client.getObject('sim')
                    print(f"[SUCCESS] Conectado ao CoppeliaSim")
                    break
                except Exception:
                    print(f"[WAITING] Tentando conectar... ({attempt + 1}/20)")
                    time.sleep(1)
            else:
                raise TimeoutError("Não foi possível conectar ao CoppeliaSim.")
    
    def rDisconnect(self):
        if self.sim is not None:
            self.sim.stopSimulation()
            print("[SUCCESS] Desconectado do CoppeliaSim")
            self.sim = None
            self.client = None

        if self.pFlag.Connected == 1:
            self.node.destroy_node()
            rclpy.shutdown()
            Pioneer3DX.RosInitialized = False
            print("[INFO] ROS encerrado com sucesso.")

    def rOpenScene(self,scene):
        if self.pFlag.Opened == 0:
            self.rConnect()
        
        if self.sim.getSimulationState() != self.sim.simulation_stopped:
            self.sim.stopSimulation()
            time.sleep(1)

        scene_path = os.path.abspath(scene)
        result = self.sim.loadScene(scene_path)
        if result == 0:
            raise RuntimeError("Erro ao carregar a cena.")
        self.pFlag.Scene = 1
        self.sim.startSimulation()
        self.robot_handle = self.sim.getObject('/PioneerP3DX')
        self.left_motor_handle = self.sim.getObject('/PioneerP3DX/leftMotor')
        self.right_motor_handle = self.sim.getObject('/PioneerP3DX/rightMotor')

        position = self.pPos.X[0:3].flatten().tolist()
        quaternion = R.from_euler('z', self.pPos.X[5, 0]).as_quat()
        quaternion = [0, 0, quaternion[2], quaternion[3]]
        self.sim.setObjectPose(self.robot_handle, -1, position + quaternion)

    def rGetSensorData(self):
        self.pPos.Xa = self.pPos.X.copy()

        if self.pFlag.Connected == 1:
            with self.lock:
                self.pPos.X[6:12] = (self.pPos.X[0:6] - self.pPos.Xa[0:6]) / self.pPar.Ts
        elif self.pFlag.Scene == 1:
            pose = self.sim.getObjectPose(self.robot_handle, -1)
            position = pose[0:3]
            quaternion = pose[3:7]
            r = R.from_quat(quaternion)
            euler = r.as_euler('xyz', degrees=False)
            self.pPos.X[0:6] = np.array(position + list(euler)).reshape((6, 1))
            self.pPos.X[6:12] = (self.pPos.X[0:6] - self.pPos.Xa[0:6]) / self.pPar.Ts

    def rSendControlSignals(self):
        if self.pFlag.Connected == 1:
            twist = Twist()
            twist.linear.x = float(self.pSC.Ud[0, 0])
            twist.angular.z = float(self.pSC.Ud[1, 0])
            self.cmd_pub.publish(twist)

        if self.pFlag.Scene == 1:
            vel_left = (self.pSC.Ud[0, 0] - self.pSC.Ud[1, 0]*0.331/2)/0.0975
            vel_right = (self.pSC.Ud[0, 0] + self.pSC.Ud[1, 0]*0.331/2)/0.0975
            vel_left = np.clip(vel_left, -12.3, 12.3)
            vel_right = np.clip(vel_right, -12.3, 12.3)
            self.sim.setJointTargetVelocity(self.left_motor_handle, vel_left)
            self.sim.setJointTargetVelocity(self.right_motor_handle, vel_right)

    def sController(self):
        A = np.array([
            [np.cos(self.pPos.X[5, 0]), -self.pPar.a * np.sin(self.pPos.X[5, 0])],
            [np.sin(self.pPos.X[5, 0]),  self.pPar.a * np.cos(self.pPos.X[5, 0])]
        ])

        Kd = np.diag([0.1, 0.1])
        self.pPos.Xtil = self.pPos.Xd - self.pPos.X
        self.pSC.Ud = np.linalg.pinv(A) @ (self.pPos.Xd[[6, 7]] + Kd @ self.pPos.Xtil[[0, 1]])
