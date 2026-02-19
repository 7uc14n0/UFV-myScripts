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
        self.z_max = 1.0  # Altura máxima

        # Configurar visualização Open3D
        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600)
        self.point_cloud = o3d.geometry.PointCloud()
        self.geometry_added = False
        self.vis.get_render_option().point_size = 1.5  # Ajusta o tamanho dos pontos na visualização

        # Criar eixos X e Y
        self.axis_x = self.create_axis([1, 0, 0])  # Vermelho
        self.axis_y = self.create_axis([0, 1, 0])  # Verde
        self.vis.add_geometry(self.axis_x)
        self.vis.add_geometry(self.axis_y)

    def create_axis(self, direction):
        """ Cria um eixo na direção especificada """
        points = [[0, 0, 0], direction]
        lines = [[0, 1]]
        colors = [[1, 0, 0] if direction == [1, 0, 0] else [0, 1, 0]]  # Vermelho para X, Verde para Y
        line_set = o3d.geometry.LineSet()
        line_set.points = o3d.utility.Vector3dVector(points)
        line_set.lines = o3d.utility.Vector2iVector(lines)
        line_set.colors = o3d.utility.Vector3dVector(colors)
        return line_set

    def callback(self, msg):
        print("callback")
        self.get_logger().info(f"Received PointCloud2 message with {len(msg.data)} bytes of data.")

        points = self.convert_pointcloud2_to_numpy(msg)
        if len(points) == 0:
            self.get_logger().warn("No points extracted from PointCloud2 message.")
            return

        points = points[(points[:, 2] >= self.z_min) & (points[:, 2] <= self.z_max)]
        if len(points) == 0:
            self.get_logger().warn(f"No points within the Z range ({self.z_min}, {self.z_max}).")
            return

        # Atualizar visualização Open3D
        self.point_cloud.points = o3d.utility.Vector3dVector(points)
        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)

        self.vis.poll_events()
        self.vis.update_renderer()

    def convert_pointcloud2_to_numpy(self, msg):
        print("converteu")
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
    tmax = 60  # Tempo máximo de execução (segundos)

    while (time.time() - start_time) < tmax:
        rclpy.spin_once(node, timeout_sec=0.1) 

    node.vis.destroy_window()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
