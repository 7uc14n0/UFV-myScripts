## Este script lê um arquivo rosbag2 e exibe os dados de nuvem de pontos em 3D usando Open3D.
# Exibe os pontos acumulados em um espaço tridimensional, filtrando por altura Z.
# O robô é representado por um marcador com linhas azuis e vermelhas nos eixos X e Y, respectivamente.
# com o objetivo de visualizar a trajetória do robô em um ambiente 3D.
# OBS: Ainda não está funcionando corretamente, pois o robô não está se movendo.
# OBS: O robô não está se movendo, pois o marcador não está sendo atualizado com a nova posição do robô.
import time
import numpy as np
import open3d as o3d
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py
import struct
from sensor_msgs.msg import PointCloud2

class LidarBagReader:
    def __init__(self, bag_path, topic_name,robot_marker):
        # Inicializa o leitor do rosbag2
        self.reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        self.reader.open(storage_options, converter_options)

        self.topic_name = topic_name
        self.robot_marker = robot_marker
        self.z_min = 0.0  # Altura mínima
        self.z_max = 1.5  # Altura máxima
        self.accumulated_points = []

        # Configuração da visualização Open3D
        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600)
        self.point_cloud = o3d.geometry.PointCloud()
        self.geometry_added = False

        # Ajustar tamanho dos pontos
        self.vis.get_render_option().point_size = 0.5

    def read_bag(self):
        """Lê e processa os dados do rosbag2 iterativamente."""
        while self.reader.has_next():
            topic, data, _ = self.reader.read_next()
            if topic == self.topic_name:
                msg = deserialize_message(data, PointCloud2)
                new_points = self.convert_pointcloud2_to_numpy(msg)

                # Filtrar pontos pela altura Z
                new_points = new_points[(new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]

                # Acumular pontos
                self.accumulated_points.extend(new_points)

                # Atualizar visualização Open3D
                self.update_visualization()
                time.sleep(0.1)  # Simula recebimento dos dados em tempo real
        print("Fim da leitura do arquivo.")

    def convert_pointcloud2_to_numpy(self, msg):
        """Converte um PointCloud2 do ROS2 para um array NumPy (x, y, z)."""
        point_step = msg.point_step
        data = msg.data
        points = []

        for i in range(0, len(data), point_step):
            try:
                x, y, z = struct.unpack_from('fff', data, i)
                points.append([x, y, z])
            except struct.error:
                print(f"Erro ao processar ponto na posição {i}")
                continue

        return np.array(points)

    def update_visualization(self):
        """Atualiza a visualização do Open3D com os pontos acumulados."""
        self.point_cloud.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud)
            self.vis.add_geometry(self.robot_marker)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)
            self.vis.update_geometry(self.robot_marker)

        self.vis.poll_events()
        self.vis.update_renderer()

    def run(self):
        """Executa a leitura e visualização dos dados."""
        self.read_bag()
        self.vis.run()
        #self.vis.destroy_window()

def create_robot_marker(line_length=1.0):
    """Cria um marcador com linha azul no eixo X e linha vermelha no eixo Y para indicar a posição do robô."""
    line_set = o3d.geometry.LineSet()

    # Posição do robô (origem)
    origin = np.array([0, 0, 0])

    # Definição das linhas nos eixos X e Y
    x_axis = np.array([[0.0, 0.0, 0.0], [line_length, 0.0, 0.0]])  # Linha no eixo X (azul)
    y_axis = np.array([[0.0, 0.0, 0.0], [0.0, line_length, 0.0]])  # Linha no eixo Y (vermelho)

    points = np.vstack((x_axis, y_axis))  # Juntar os pontos das linhas
    lines = [[0, 1], [2, 3]]  # Conectar pontos para formar as linhas

    line_set.points = o3d.utility.Vector3dVector(points)
    line_set.lines = o3d.utility.Vector2iVector(lines)

    # Definição das cores: azul para X, vermelho para Y
    line_set.colors = o3d.utility.Vector3dVector([[0, 0, 1], [1, 0, 0]])  # Azul (X), Vermelho (Y)

    return line_set

def main():
    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/GESEP_CROS/rosbag2_2025_01_28-09_21_32/rosbag2_2025_01_28-09_21_32_0.db3"
    topic_name = "/unilidar/cloud"

    # Criar o marcador do robô
    robot_marker = create_robot_marker()

    bag_reader = LidarBagReader(bag_path, topic_name,robot_marker)
    bag_reader.run()

if __name__ == '__main__':
    main()