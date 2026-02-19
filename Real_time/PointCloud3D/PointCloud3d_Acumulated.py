import time
import numpy as np
import open3d as o3d
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import struct

class LidarSubscriber(Node):
    def __init__(self):
        super().__init__('python_node')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/unilidar/cloud',
            self.callback,
            10
        )
        self.subscription  # Previne aviso de variável não usada

        # Limites de altura
        self.z_min = 0.0  # Altura mínima
        self.z_max = 1.5
        # Lista para armazenar pontos acumulados
        self.accumulated_points = []

        # Configurar visualização Open3D
        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600)
        self.point_cloud = o3d.geometry.PointCloud()
        self.geometry_added = False 

        # Ajustar tamanho dos pontos na visualização
        self.vis.get_render_option().point_size = 0.5

    def callback(self, msg):
        print("callback")
        
        # Converter PointCloud2 → NumPy
        new_points = self.convert_pointcloud2_to_numpy(msg)

        # Filtrar pontos pela altura Z
        new_points = new_points[(new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]

        # Acumular pontos
        self.accumulated_points.extend(new_points)

        # Atualizar visualização Open3D
        print("atualizando 3d")
        self.point_cloud.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))
        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)
        self.vis.poll_events()
        self.vis.update_renderer()
        print("atualizou 3d")

    def convert_pointcloud2_to_numpy(self, msg):
        print("converteu")
        """ Converte um PointCloud2 do ROS2 para um array NumPy (x, y, z). """
        point_step = msg.point_step  # Tamanho de um ponto (bytes)
        data = msg.data  # Dados binários
        points = []
        for i in range(0, len(data), point_step):
            try:
                x, y, z = struct.unpack_from('fff', data, i)
                points.append([x, y, z])
            except struct.error:
                self.get_logger().warn(f"Error unpacking data at index {i}.")
                continue

        return np.array(points)

def main():
    rclpy.init()
    node = LidarSubscriber()
    start_time = time.time()
    tmax = 180  # Tempo máximo de execução (segundos)

    while (time.time() - start_time) < tmax:
        rclpy.spin_once(node, timeout_sec=0.1) 
        print("rodando")

    #node.vis.destroy_window()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
