import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import sys
#sys.path.append('/home/luciano/.local/lib/python3.10/site-packages')
#import scipy 
import time
import open3d as o3d
from scipy.spatial.transform import Rotation as R


class BoxVolumeEstimator(Node):
    def __init__(self):
        # controle tempo de exibição
        self.start_time = time.time()
        self.duration = 60  # segundos para salvar e mostrar resultado
        self.saved = False
        super().__init__('box_volume_estimator')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/unilidar/cloud',
            self.pointcloud_callback,
            10)
        self.publisher_marker = self.create_publisher(Marker, '/box_volume_marker', 10)
        self.publisher_cloud = self.create_publisher(PointCloud2, '/box_segmented_cloud', 10)
        self.accumulated_cloud = o3d.geometry.PointCloud()


    def pointcloud_callback(self, msg):
        cloud_points = np.array(list(pc2.read_points(msg, skip_nans=True)))
        if cloud_points.shape[0] == 0:
            return

        o3d_cloud = self.convert_to_open3d(cloud_points)
        filtered_cloud = self.preprocess_point_cloud(o3d_cloud)
        self.accumulated_cloud += filtered_cloud
        box, volume = self.segment_box_and_calculate_volume(filtered_cloud)

        if box is not None:
            box_cloud = filtered_cloud.crop(box)
            self.publish_segmented_cloud(box_cloud, msg.header)
            self.publish_marker(volume, box, msg.header)
        else:
            self.publish_segmented_cloud(filtered_cloud, msg.header)
        
        # Verifica tempo decorrido para salvar apenas uma vez
        current_time = time.time()
        if not self.saved and (current_time - self.start_time) >= self.duration:
            self.saved = True
            self.get_logger().info(f"[INFO] Tempo decorrido ({self.duration}s). Salvando nuvem acumulada e exibindo dados...")

            # Salvar nuvem acumulada
            o3d.io.write_point_cloud("nuvem_acumulada.pcd", self.accumulated_cloud)
            self.get_logger().info("Nuvem acumulada salva como 'nuvem_acumulada.pcd'")

            # Recalcular a caixa na nuvem acumulada
            box, volume = self.segment_box_and_calculate_volume(self.accumulated_cloud)

            if box is not None:
                self.get_logger().info(f"Medidas da caixa (CxLxH): {self.dimensions['comprimento']:.3f} x {self.dimensions['largura']:.3f} x {self.dimensions['altura']:.3f} m")
                self.get_logger().info(f"Volume estimado (final): {volume:.3f} m³")
            else:
                self.get_logger().warn("Nenhuma caixa foi segmentada na nuvem acumulada.")

    def convert_to_open3d(self, cloud_points):
        points = np.array([[p[0], p[1], p[2]] for p in cloud_points], dtype=np.float64)
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        return pcd
    
    def apply_limits(self, cloud, xlim, ylim, zlim):
        points = np.asarray(cloud.points)
        mask = (
            (points[:, 0] >= xlim[0]) & (points[:, 0] <= xlim[1]) &
            (points[:, 1] >= ylim[0]) & (points[:, 1] <= ylim[1]) &
            (points[:, 2] >= zlim[0]) & (points[:, 2] <= zlim[1])
        )
        filtered_points = points[mask]
        filtered_cloud = o3d.geometry.PointCloud()
        filtered_cloud.points = o3d.utility.Vector3dVector(filtered_points)
        return filtered_cloud

    def preprocess_point_cloud(self, cloud):
        # Filtro voxel
        voxel_down = cloud.voxel_down_sample(voxel_size=0.01)

        # Remoção do chão (agora considerando o chão no +Z)
        plane_model, inliers = voxel_down.segment_plane(distance_threshold=0.01,
                                                        ransac_n=3,
                                                        num_iterations=1000)

        [a, b, c, d] = plane_model
        if c > 0.5:  # Z como componente dominante → chão voltado para cima
            cloud_without_ground = voxel_down.select_by_index(inliers, invert=True)
        else:
            cloud_without_ground = voxel_down

        # Limites de filtro (ajuste conforme sua cena)
        xlim = (-0.5, 1.5)
        ylim = (-1.0, 1.5)
        zlim = (0.0, 1.5)

        filtered = self.apply_limits(cloud_without_ground, xlim, ylim, zlim)
        return filtered

    def segment_box_and_calculate_volume(self, cloud):
        if len(cloud.points) < 20:
            return None, 0.0

        labels = np.array(cloud.cluster_dbscan(eps=0.05, min_points=20, print_progress=False))
        if labels.max() < 0:
            return None, 0.0

        # Seleciona maior cluster
        largest_label = np.bincount(labels[labels >= 0]).argmax()
        indices = np.where(labels == largest_label)[0]
        largest_cluster = cloud.select_by_index(indices)

        obb = largest_cluster.get_oriented_bounding_box()
        obb.color = (1, 0, 0)

        extent = obb.extent
        volume = extent[0] * extent[1] * extent[2]

        # Identificar eixo mais alinhado ao eixo Z global (altura)
        z_axis_global = np.array([0, 0, 1])
        rot = obb.R  # matriz 3x3, colunas = eixos locais da OBB no sistema global
        projections = np.abs(rot.T @ z_axis_global)  # produto escalar entre cada eixo local e o eixo Z global
        height_index = np.argmax(projections)

        # Mapear altura, comprimento e largura conforme:
        # Altura: mais alinhada ao Z
        # Comprimento: maior das duas restantes
        # Largura: menor das duas restantes
        other_indices = [i for i in range(3) if i != height_index]
        other_extents = [extent[i] for i in other_indices]
        sorted_indices = sorted(zip(other_extents, other_indices), reverse=True)

        comprimento_index = sorted_indices[0][1]
        largura_index = sorted_indices[1][1]

        # Armazenar valores para uso nos marcadores
        self.dimensions = {
            'altura': extent[height_index],
            'comprimento': extent[comprimento_index],
            'largura': extent[largura_index]
        }

        return obb, volume


    def publish_marker(self, volume, box, header):
        # Texto do volume (acima da caixa como antes)
        text_marker = Marker()
        text_marker.header = header
        text_marker.ns = 'box_volume'
        text_marker.id = 0
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = float(box.center[0])
        text_marker.pose.position.y = float(box.center[1])
        text_marker.pose.position.z = float(box.center[2] + box.extent[2] / 2 + 0.05)
        text_marker.scale.z = 0.1
        text_marker.color.a = 1.0
        text_marker.color.r = 1.0
        text_marker.color.g = 1.0
        text_marker.color.b = 1.0
        text_marker.text = f'Volume: {volume:.3f} m³'
        self.publisher_marker.publish(text_marker)

        # Marker da caixa (mantido igual)
        cube_marker = Marker()
        cube_marker.header = header
        cube_marker.ns = 'box_marker'
        cube_marker.id = 1
        cube_marker.type = Marker.CUBE
        cube_marker.action = Marker.ADD
        cube_marker.pose.position.x = float(box.center[0])
        cube_marker.pose.position.y = float(box.center[1])
        cube_marker.pose.position.z = float(box.center[2])

        rot = R.from_matrix(box.R)
        quat = rot.as_quat()
        cube_marker.pose.orientation.x = quat[0]
        cube_marker.pose.orientation.y = quat[1]
        cube_marker.pose.orientation.z = quat[2]
        cube_marker.pose.orientation.w = quat[3]

        cube_marker.scale.x = float(box.extent[0])
        cube_marker.scale.y = float(box.extent[1])
        cube_marker.scale.z = float(box.extent[2])
        cube_marker.color.a = 0.5
        cube_marker.color.r = 0.0
        cube_marker.color.g = 1.0
        cube_marker.color.b = 0.0
        self.publisher_marker.publish(cube_marker)

        # Marcadores organizados ao lado da tela (em colunas)
        labels = [
            f'C: {self.dimensions["comprimento"]:.2f}m',
            f'L: {self.dimensions["largura"]:.2f}m',
            f'H: {self.dimensions["altura"]:.2f}m'
        ]

        fixed_x = 1.0  # Lado direito da tela
        fixed_y_start = 0.0
        fixed_z = 1.0

        for i, label in enumerate(labels):
            m = Marker()
            m.header = header
            m.ns = 'box_dimensions'
            m.id = i + 10
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD

            m.pose.position.x = fixed_x
            m.pose.position.y = fixed_y_start - i * 0.12
            m.pose.position.z = fixed_z
            m.scale.z = 0.08
            m.color.a = 1.0
            m.color.r = 1.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.text = labels[i]
            self.publisher_marker.publish(m)

    def publish_segmented_cloud(self, cloud, header):
        np_points = np.asarray(cloud.points)
        if np_points.shape[0] == 0:
            return
        cloud_msg = pc2.create_cloud_xyz32(header, np_points)
        self.publisher_cloud.publish(cloud_msg)

def main(args=None):
    rclpy.init(args=args)
    node = BoxVolumeEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
