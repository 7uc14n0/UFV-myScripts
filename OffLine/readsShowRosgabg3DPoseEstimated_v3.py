##Script para ler e exibir nuvens de pontos 3D a partir de um arquivo rosbag2
# e estimar a pose do robô usando Open3D.
# Importações necessárias
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
import sensor_msgs.msg._point_cloud2 as pc2
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R
from rclpy.duration import Duration
import rosbag2_py
#import matplotlib as plt

# Função para converter dados do PointCloud2 para um numpy array
def pc2_to_array(pc_data):
    return np.array(list(pc2.read_points(pc_data, field_names=("x", "y", "z"), skip_nans=True)))

# Função para estimar a pose e gerar o SLAM (aproximação simples para este exemplo)
def estimate_pose(trajectory, point_cloud):
    center_of_mass = np.mean(point_cloud, axis=0)  # Média das coordenadas X, Y, Z
    return center_of_mass

# Função para exibir a nuvem de pontos 3D com Open3D
def plot_point_cloud_open3d(point_cloud):
    # Criar o objeto PointCloud do Open3D
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(point_cloud)
    
    # Visualizar a nuvem de pontos
    o3d.visualization.draw_geometries([pcd])

class LidarSLAMNode(Node):
    def __init__(self):
        super().__init__('lidar_slam_node')
        self.trajectory = []  # Trajetória acumulada
        self.resolution = 30
        self.z_min = 0  # Limite mínimo de altura
        self.z_max = 1.5  # Limite máximo de altura

    def process_rosbag(self, bagfile):
        # Iniciar o leitor rosbag2
        reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bagfile, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    
        reader.open(storage_options, converter_options)
        
        # Iterar sobre os tópicos no arquivo bag
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic == '/unilidar/cloud':  # Verificar o tópico do LiDAR
                msg = deserialize_message(data, PointCloud2)
                points = pc2_to_array(msg)
                
                # Filtrar os pontos pela altura Z
                filtered_points = points[(points[:, 2] >= self.z_min) & (points[:, 2] <= self.z_max), :]
                
                # Estimar a pose
                pose = estimate_pose(self.trajectory, filtered_points)
                
                # Adicionar à trajetória
                self.trajectory.append(pose)
                
                # Exibir a nuvem de pontos com Open3D
                plot_point_cloud_open3d(filtered_points)
                
                # Plotar a trajetória (apenas X, Y)
                trajectory_np = np.array(self.trajectory)
                plt.figure(2)
                plt.plot(trajectory_np[:, 0], trajectory_np[:, 1], '-r', linewidth=2)
                plt.xlabel('X (m)')
                plt.ylabel('Y (m)')
                plt.title('Trajetória do Robô')
                plt.grid(True)
                plt.draw()
                plt.pause(0.01)

def main():
    rclpy.init()
    node = LidarSLAMNode()

    # Caminho para o arquivo .bag (substitua pelo seu caminho)
    bagfile = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/GESEP_CROS/rosbag2_2025_01_28-09_21_32/rosbag2_2025_01_28-09_21_32_0.db3"
    
    # Processar o arquivo .bag
    node.process_rosbag(bagfile)

    # Fechar o nó após a execução
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
