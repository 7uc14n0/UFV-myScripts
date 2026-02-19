### Script para ler um arquivo .db3 do ROS2, extrair nuvens de pontos e a trajetória do robô, e exibir ambos usando Open3D.
#     line_set.colors = o3d.utility.Vector3dVector([[0, 0, 1], [1, 0, 0]])  # Azul para X, vermelho para Y
#     return line_set
# -*- coding: utf-8 -*-
# Script para ler um arquivo .db3 do ROS2, extrair nuvens de pontos e a trajetória do robô, e exibir ambos usando Open3D.
# Importações necessárias
import numpy as np
import open3d as o3d
import struct
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry  # Para leitura da posição do robô

def convert_pointcloud2_to_numpy(msg):
    """ Converte PointCloud2 do ROS2 para NumPy (x, y, z). """
    point_step = msg.point_step  # Bytes por ponto
    data = msg.data  # Dados binários

    points = []
    for i in range(0, len(data), point_step):
        x, y, z = struct.unpack_from('fff', data, i)
        points.append([x, y, z])

    return np.array(points)

def read_ros2_bag(bag_path, topic_name_pc, topic_name_odom):
    """ Lê um arquivo .db3 e retorna os pontos e a trajetória do robô. """
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    
    reader.open(storage_options, converter_options)

    z_min, z_max = 0.0, 1.0  # Altura mínima e máxima da nuvem de pontos
    points_list = []
    trajectory = []  # Lista para armazenar a trajetória do robô

    while reader.has_next():
        topic, data, _ = reader.read_next()
        
        if topic == topic_name_pc:  # Se for o tópico da nuvem de pontos
            msg = deserialize_message(data, PointCloud2)
            points = convert_pointcloud2_to_numpy(msg)
            new_points = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
            points_list.append(new_points)

        elif topic == topic_name_odom:  # Se for o tópico da odometria
            msg = deserialize_message(data, Odometry)
            x = msg.pose.pose.position.x
            y = msg.pose.pose.position.y
            z = msg.pose.pose.position.z
            trajectory.append([x, y, z])  # Salvar posição do robô

    return (np.vstack(points_list) if points_list else np.array([]),
            np.array(trajectory) if trajectory else np.array([]))

def create_lineset(trajectory):
    """ Cria uma representação visual da trajetória do robô como linhas. """
    if trajectory.shape[0] < 2:
        return None  # Se não houver pontos suficientes para uma linha, não exibir nada

    lines = [[i, i + 1] for i in range(len(trajectory) - 1)]  # Conectar pontos sequenciais
    colors = [[1, 0, 0] for _ in lines]  # Cor vermelha para a trajetória

    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(trajectory)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(colors)

    return line_set

def main():
    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/GESEP_CROS/rosbag2_2025_01_28-09_21_32/rosbag2_2025_01_28-09_21_32_0.db3"
    topic_name_pc = "/unilidar/cloud"
    topic_name_odom = "/pose"  # Ajuste conforme necessário

    print("Lendo dados do ROS 2 bag...")
    points, trajectory = read_ros2_bag(bag_path, topic_name_pc, topic_name_odom)
    
    if points.size == 0:
        print("Nenhum ponto encontrado no arquivo bag.")
        return
    if trajectory.size == 0:
        print("Nenhuma trajetória encontrada no arquivo bag.")
        #return

    print(f"{len(points)} pontos carregados e {len(trajectory)} posições na trajetória.")

    # Criar objetos Open3D
    point_cloud = o3d.geometry.PointCloud()
    point_cloud.points = o3d.utility.Vector3dVector(points)

    trajectory_lineset = create_lineset(trajectory)

    # Criar visualizador
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="PointCloud + Trajectory Viewer")
    vis.add_geometry(point_cloud)
    if trajectory_lineset:
        vis.add_geometry(trajectory_lineset)

    # Ajustar tamanho dos pontos
    render_option = vis.get_render_option()
    render_option.point_size = 0.3  # Ajuste conforme necessário

    vis.run()
    vis.destroy_window()

if __name__ == "__main__":
    main()
