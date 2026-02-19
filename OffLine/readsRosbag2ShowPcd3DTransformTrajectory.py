##Este código lê um rosbag2 com dados de nuvem de pontos 3D e exibe a nuvem de pontos em tempo real usando Open3D.
# O código também alinha a nuvem de pontos usando ICP (Iterative Closest Point) e exibe a trajetória do robô.
# OBS: Ainda não está funcionando corretamente, pois o ICP não está alinhando a nuvem de pontos corretamente.

# Importa as bibliotecas necessárias
import time
import numpy as np
import open3d as o3d
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py
import struct
from sensor_msgs.msg import PointCloud2
import copy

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
        """Lê e processa os dados do rosbag2 iterativamente e alinha com ICP, mantendo o mapa fixo e calculando a trajetória do robô."""
        global_map = o3d.geometry.PointCloud()  # Mapa fixo de referência
        robot_trajectory = []  # Lista para armazenar a trajetória do robô
        current_pose = np.eye(4)  # Matriz identidade (posição inicial do robô)

        while self.reader.has_next():
            topic, data, _ = self.reader.read_next()
            if topic == self.topic_name:
                msg = deserialize_message(data, PointCloud2)
                new_points = self.convert_pointcloud2_to_numpy(msg)

                # Filtrar pontos pela altura Z
                new_points = new_points[(new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]

                # Criar nuvem Open3D da nova leitura
                new_cloud = o3d.geometry.PointCloud()
                new_cloud.points = o3d.utility.Vector3dVector(new_points)

                # Alinhar a nova nuvem ao mapa global usando ICP
                transformation, current_pose = align_with_icp(global_map, new_cloud, current_pose)
                new_cloud.transform(transformation)  # Aplica a transformação estimada

                # Atualizar a nuvem de referência global acumulando pontos
                global_map.points.extend(new_cloud.points)

                # Atualizar trajetória do robô
                robot_position = current_pose[:3, 3]  # Extrai (x, y, z) da matriz de pose
                robot_trajectory.append(robot_position)

                # Atualizar visualização
                self.accumulated_points = np.asarray(global_map.points)
                self.update_visualization()
                self.update_robot_trajectory(robot_trajectory)  # Adicionar função para visualizar trajetória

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
            #self.vis.add_geometry(self.robot_marker)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)
            #self.vis.update_geometry(self.robot_marker)

        self.vis.poll_events()
        self.vis.update_renderer()

    def run(self):
        """Executa a leitura e visualização dos dados."""
        self.read_bag()
        self.vis.run()
        #self.vis.destroy_window()

    def update_robot_trajectory(self, robot_trajectory):
        """ Atualiza a visualização da trajetória do robô. """
        trajectory_points = np.array(robot_trajectory)
        trajectory_cloud = o3d.geometry.PointCloud()
        trajectory_cloud.points = o3d.utility.Vector3dVector(trajectory_points)

        # Cor vermelha para trajetória
        colors = np.tile([1, 0, 0], (trajectory_points.shape[0], 1))
        trajectory_cloud.colors = o3d.utility.Vector3dVector(colors)

        if not hasattr(self, 'trajectory_geometry_added'):
            self.vis.add_geometry(trajectory_cloud)
            self.trajectory_geometry_added = True
        else:
            self.vis.update_geometry(trajectory_cloud)
        
        self.vis.poll_events()
        self.vis.update_renderer()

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

def align_with_icp(global_map, new_cloud, current_pose):
    """ Usa ICP para alinhar a nova nuvem ao mapa global e retorna a transformação aplicada. """
    if len(global_map.points) == 0:
        return np.eye(4), current_pose  # Se o mapa está vazio, retorna identidade

    # Configuração do ICP
    threshold = 0.2  # Distância máxima para correspondência
    trans_init = np.eye(4)  # Transformação inicial identidade

    # Executa o ICP
    reg_p2p = o3d.pipelines.registration.registration_icp(
        new_cloud, global_map, threshold, trans_init,
        o3d.pipelines.registration.TransformationEstimationPointToPoint()
    )

    transformation = reg_p2p.transformation  # Matriz de transformação do ICP

    # Atualiza a posição do robô aplicando a transformação acumulada
    new_pose = np.dot(current_pose, transformation)

    return transformation, new_pose



def main():
    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/GESEP_CROS/rosbag2_2025_01_28-09_21_32/rosbag2_2025_01_28-09_21_32_0.db3"
    topic_name = "/unilidar/cloud"

    # Criar o marcador do robô
    robot_marker = create_robot_marker()

    bag_reader = LidarBagReader(bag_path, topic_name,robot_marker)
    bag_reader.run()

if __name__ == '__main__':
    main()
