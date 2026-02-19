import numpy as np
import open3d as o3d
import struct
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from slam_toolbox.srv import SerializePoseGraph

# Converte PointCloud2 para NumPy

def convert_pointcloud2_to_numpy(msg):
    point_step = msg.point_step
    data = msg.data
    points = [struct.unpack_from('fff', data, i) for i in range(0, len(data), point_step)]
    return np.array(points)

# Lê o rosbag2 e executa o SLAM

def run_slam_from_rosbag(bag_path, topic_name_pc):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    
    reader.open(storage_options, converter_options)
    
    z_min, z_max = 0.0, 1.0  # Limite da altura
    points_list = []
    poses = []

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == topic_name_pc:
            msg = deserialize_message(data, PointCloud2)
            points = convert_pointcloud2_to_numpy(msg)
            new_points = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
            points_list.append(new_points)
            # Aqui deve-se chamar a API do SLAM para atualizar as poses do robô
            pose = [0, 0, 0]  # Placeholder para a posição do robô obtida do SLAM
            poses.append(pose)

    return (np.vstack(points_list) if points_list else np.array([]),
            np.array(poses) if poses else np.array([]))

# Criação do mapa de ocupação 3D

def create_occupancy_grid(points):
    voxel_size = 0.05
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    voxel_grid = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd, voxel_size)
    return voxel_grid

# Criar trajetória do robô

def create_lineset(trajectory):
    if trajectory.shape[0] < 2:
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
    bag_path = "/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/BBT/rosbag2_2025_02_05-09_35_08/rosbag2_2025_02_05-09_35_08_0.db3"
    topic_name_pc = "/unilidar/cloud"

    print("Executando SLAM e lendo dados do ROS 2 bag...")
    points, trajectory = run_slam_from_rosbag(bag_path, topic_name_pc)
    
    if points.size == 0:
        print("Nenhum ponto encontrado no arquivo bag.")
        return
    if trajectory.size == 0:
        print("Nenhuma trajetória encontrada no arquivo bag.")
        return

    print(f"{len(points)} pontos carregados e {len(trajectory)} posições na trajetória.")

    occupancy_grid = create_occupancy_grid(points)
    trajectory_lineset = create_lineset(trajectory)

    vis = o3d.visualization.Visualizer()
    vis.create_window("Occupancy Grid + Trajectory")
    vis.add_geometry(occupancy_grid)
    if trajectory_lineset:
        vis.add_geometry(trajectory_lineset)
    vis.run()
    vis.destroy_window()

if __name__ == "__main__":
    main()
