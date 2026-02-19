import numpy as np
import open3d as o3d
import struct
import rosbag2_py
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from robot_localization.srv import SetPose

# Converte PointCloud2 para NumPy
def convert_pointcloud2_to_numpy(msg):
    point_step = msg.point_step
    data = msg.data
    points = [struct.unpack_from('fff', data, i) for i in range(0, len(data), point_step)]
    return np.array(points)

# Obtém a pose estimada usando o robot_localization
def get_localized_pose(node):
    # Define a subscrição do tópico de pose do robot_localization
    pose_subscription = node.create_subscription(
        PoseStamped, "/odometry/filtered", lambda msg: [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], 10
    )
    # Aguarda a mensagem ser recebida
    rclpy.spin_once(node, timeout_sec=1.0)
    return pose_subscription

# Lê o rosbag2 e executa a leitura dos dados
def run_slam_from_rosbag(bag_path, topic_name_pc, topic_name_imu, node):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    
    reader.open(storage_options, converter_options)
    
    z_min, z_max = 0.0, 1.0  # Limite da altura
    points_list = []
    imu_data = []

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == topic_name_pc:
            msg = deserialize_message(data, PointCloud2)
            points = convert_pointcloud2_to_numpy(msg)
            new_points = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
            points_list.append(new_points)
        elif topic == topic_name_imu:
            imu_data.append(deserialize_message(data, Imu))

    # Obtém as poses do robot_localization
    pose = get_localized_pose(node)

    return (np.vstack(points_list) if points_list else np.array([]),
            np.array(pose) if pose else np.array([]))

# Criar mapa de ocupação 3D
def create_occupancy_grid(points):
    voxel_size = 0.05
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    voxel_grid = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd, voxel_size)
    return voxel_grid

# Criar linha de trajetória do robô
def create_lineset(trajectory):
    if trajectory is None or len(trajectory) < 2:  # Verificação para garantir que a trajetória tenha pelo menos 2 pontos
        print("Trajetória inválida ou vazia.")
        return None
    lines = [[i, i + 1] for i in range(len(trajectory) - 1)]
    colors = [[1, 0, 0] for _ in lines]
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(trajectory)
    line_set.lines = o3d.utility.Vector2iVector(lines)
    line_set.colors = o3d.utility.Vector3dVector(colors)
    return line_set

# Função principal
def main():
    rclpy.init()
    node = rclpy.create_node("slam_processing_node")

    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/BBT/rosbag2_2025_01_14-16_02_27-20250118T024725Z-001/rosbag2_2025_01_14-16_02_27/rosbag2_2025_01_14-16_02_27_0.db3"
    topic_name_pc = "/unilidar/cloud"
    topic_name_imu = "/unilidar/imu"

    print("Executando SLAM e lendo dados do ROS 2 bag...")
    points, trajectory = run_slam_from_rosbag(bag_path, topic_name_pc, topic_name_imu, node)
    
    # Verifique se os dados são válidos antes de calcular o comprimento
    if points is None or (hasattr(points, 'size') and points.size == 0):
        print("Nenhum ponto encontrado no arquivo bag.")
        return
    if trajectory is None or (hasattr(trajectory, 'size') and trajectory.size == 0):
        print("Nenhuma trajetória encontrada no arquivo bag.")
        return

    #print(f"{len(points)} pontos carregados e {len(trajectory)} posições na trajetória.")

    occupancy_grid = create_occupancy_grid(points)
    trajectory_lineset = create_lineset(trajectory)

    vis = o3d.visualization.Visualizer()
    vis.create_window("Occupancy Grid + Trajectory")
    vis.add_geometry(occupancy_grid)
    if trajectory_lineset:
        vis.add_geometry(trajectory_lineset)
    vis.run()
    vis.destroy_window()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
