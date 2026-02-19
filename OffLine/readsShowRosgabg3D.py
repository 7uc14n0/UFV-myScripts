### Script para ler um arquivo .db3 do ROS2, acumular nuvens de pontos e exibir no Open3D.
import numpy as np
import open3d as o3d
import struct
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

def convert_pointcloud2_to_numpy(msg):
    """ Converte PointCloud2 do ROS2 para NumPy (x, y, z). """
    point_step = msg.point_step  # Bytes por ponto
    data = msg.data  # Dados binários

    points = []
    for i in range(0, len(data), point_step):
        x, y, z = struct.unpack_from('fff', data, i)
        points.append([x, y, z])

    return np.array(points)

def read_ros2_bag(bag_path, topic_name):
    """ Lê um arquivo .db3 e acumula os pontos ao longo do tempo. """
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    
    reader.open(storage_options, converter_options)

    # Limites de altura
    z_min = 0.0  # Altura mínima
    z_max = 1.5  # Altura máxima
    accumulated_points = []

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == topic_name:
            msg = deserialize_message(data, PointCloud2)
            points = convert_pointcloud2_to_numpy(msg)
            # Filtrar pontos pela altura Z
            new_points = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
            accumulated_points.extend(new_points)
    
    return np.vstack(accumulated_points) if accumulated_points else np.array([])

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
    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/Volume/rosbag2_2025_04_09-14_51_08/rosbag2_2025_04_09-14_51_08_0.db3"
    topic_name = "/unilidar/cloud"

    print("Lendo dados do ROS 2 bag e acumulando nuvens de pontos...")
    points = read_ros2_bag(bag_path, topic_name)
    
    if points.size == 0:
        print("Nenhum ponto encontrado no arquivo bag.")
        return

    print(f"{len(points)} pontos carregados. Exibindo a nuvem de pontos acumulada...")

    # Criar e exibir a nuvem de pontos no Open3D
    point_cloud = o3d.geometry.PointCloud()
    point_cloud.points = o3d.utility.Vector3dVector(points)

    # Criar o marcador do robô
    robot_marker = create_robot_marker()
   
    # Criar visualizador manualmente
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="PointCloud Viewer")
    vis.add_geometry(point_cloud)
    vis.add_geometry(robot_marker)  # Adicionar marcador do robô

    # Ajustar o tamanho dos pontos
    render_option = vis.get_render_option()
    render_option.point_size = 0.5  # Ajuste conforme necessário

    vis.run()

if __name__ == "__main__":
    main()
