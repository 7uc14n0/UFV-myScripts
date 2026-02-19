import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import open3d as o3d

class BoxVolumeEstimator(Node):
    def __init__(self):
        super().__init__('box_volume_estimator')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/unilidar/cloud',
            self.pointcloud_callback,
            10)
        self.publisher_marker = self.create_publisher(Marker, '/box_volume_marker', 10)
        self.publisher_cloud = self.create_publisher(PointCloud2, '/box_segmented_cloud', 10)

    def pointcloud_callback(self, msg):
        cloud_points = np.array(list(pc2.read_points(msg, skip_nans=True)))
        if cloud_points.shape[0] == 0:
            return

        o3d_cloud = self.convert_to_open3d(cloud_points)
        filtered_cloud = self.preprocess_point_cloud(o3d_cloud)
        box, volume = self.segment_box_and_calculate_volume(filtered_cloud)

        if box is not None:
            box_cloud = filtered_cloud.crop(box)  # ← Aqui está a correção
            self.publish_segmented_cloud(box_cloud, msg.header)
        else:
            self.publish_segmented_cloud(filtered_cloud, msg.header)

        self.publish_marker(volume, msg.header)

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
        xlim = (-0.5, 1.0)
        ylim = (-0.5, 1.0)
        zlim = (0.2, 1.0)

        filtered = self.apply_limits(cloud_without_ground, xlim, ylim, zlim)
        return filtered

    def segment_box_and_calculate_volume(self, cloud):
        if len(cloud.points) < 20:
            return None, 0.0

        # Encontra a caixa delimitadora orientada
        obb = cloud.get_oriented_bounding_box()
        obb.color = (1, 0, 0)

        # Calcula volume: produto das dimensões da caixa
        extent = obb.extent  # (length, width, height)
        volume = extent[0] * extent[1] * extent[2]

        return obb, volume

    def publish_marker(self, volume, header):
        marker = Marker()
        marker.header = header
        marker.ns = 'box_volume'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 1.0
        marker.scale.z = 0.1
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.text = f'Volume: {volume:.3f} m³'
        self.publisher_marker.publish(marker)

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
