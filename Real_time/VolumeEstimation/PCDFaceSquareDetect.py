## Este código é um exemplo de como acumular pontos de um LiDAR em tempo real e exibi-los em uma janela 3D usando Open3D.
# em seguida o código idenifica o objeto a ser calculado o volume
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
        self.subscription

        self.z_min = 0.0
        self.z_max = 1.5
        self.x_min = -0.5
        self.x_max = 0.5
        self.y_min = -0.5
        self.y_max = 0.5
        self.accumulated_points = []

        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600)
        self.point_cloud = o3d.geometry.PointCloud()
        self.geometry_added = False
        self.vis.get_render_option().point_size = 0.5

    def callback(self, msg):
        new_points = self.convert_pointcloud2_to_numpy(msg)
        new_points = new_points[(new_points[:, 0] >= self.x_min) & (new_points[:, 0] <= self.x_max) &
                                (new_points[:, 1] >= self.y_min) & (new_points[:, 1] <= self.y_max) &
                                (new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]
        self.accumulated_points.extend(new_points)

        self.point_cloud.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))
        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)
        self.vis.poll_events()
        self.vis.update_renderer()

    def convert_pointcloud2_to_numpy(self, msg):
        point_step = msg.point_step
        data = msg.data
        points = []
        for i in range(0, len(data), point_step):
            try:
                x, y, z = struct.unpack_from('fff', data, i)
                points.append([x, y, z])
            except struct.error:
                continue
        return np.array(points)

    def identify_top_face(self):
        print("Iniciando identificação da face retangular...")

        # Criar nuvem de pontos a partir dos acumulados
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

        # Filtro 1: Downsampling com voxel grid
        voxel_size = 0.01  # 1 cm
        pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

        # Filtro 2: Remoção de outliers estatísticos
        nb_neighbors = 50
        std_ratio = 0.5
        pcd, ind = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors,
                                                std_ratio=std_ratio)

        # Segmentação de plano com RANSAC
        plane_model, inliers = pcd.segment_plane(distance_threshold=0.001,
                                                ransac_n=3,
                                                num_iterations=1000)
        [a, b, c, d] = plane_model
        normal = np.array([a, b, c])
        normal /= np.linalg.norm(normal)

        if np.abs(np.dot(normal, [0, 0, 1])) > 0.95:
            print("Plano horizontal detectado. Desenhando retângulo sobre a face...")
            face_points = pcd.select_by_index(inliers)

            # Obtem bounding box alinhado aos eixos
            bbox = face_points.get_oriented_bounding_box() #bbox = face_points.get_axis_aligned_bounding_box()
            bbox.color = (0, 1, 0)  # Verde

            # Mostrar resultado com a face detectada
            o3d.visualization.draw_geometries([pcd, bbox],
                                            window_name="Face retangular detectada",
                                            width=800,
                                            height=600)
        else:
            print("Nenhum plano horizontal adequado foi detectado.")

def main():
    rclpy.init()
    node = LidarSubscriber()
    start_time = time.time()
    tmax = 60  # Tempo de aquisição

    while (time.time() - start_time) < tmax:
        rclpy.spin_once(node, timeout_sec=0.1)

    # Após tempo, detectar a face retangular
    node.identify_top_face()


    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

