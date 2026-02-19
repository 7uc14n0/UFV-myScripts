import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
import rosbag2_py
import struct
import time
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
import open3d as o3d  # Certifique-se de que o Open3D está instalado


class RosbagPointCloudPublisher(Node):
    def __init__(self, bag_path, topic_name, publish_topic):
        super().__init__('rosbag_pcd_publisher')

        # Criar o publisher
        self.publisher = self.create_publisher(PointCloud2, publish_topic, 10)
        
        # Configurar leitor do rosbag2
        self.reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        self.reader.open(storage_options, converter_options)

        self.topic_name = topic_name
        self.z_min = 0.0  # Altura mínima
        self.z_max = 1.5  # Altura máxima

        self.accumulated_points = []  # Lista para armazenar todos os pontos

    def read_and_publish(self):
        """Lê os dados do rosbag2, acumula e publica no tópico."""
        while self.reader.has_next():
            topic, data, _ = self.reader.read_next()
            if topic == self.topic_name:
                msg = deserialize_message(data, PointCloud2)
                new_points, intensities = self.convert_pointcloud2_to_numpy(msg)

                # Filtrar pontos pela altura Z
                mask = (new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)
                filtered_points = new_points[mask]
                filtered_intensities = intensities[mask]

                # Acumular pontos
                self.accumulated_points.append((filtered_points, filtered_intensities))

                # Converter lista acumulada para numpy
                all_points = np.vstack([p for p, _ in self.accumulated_points])
                all_intensities = np.hstack([i for _, i in self.accumulated_points])

                # Aplicar downsampling
                filtered_points, filtered_intensities = self.apply_downsampling(filtered_points, filtered_intensities, voxel_size=0.05)

                # Aplicar remoção de outliers
                filtered_points, filtered_intensities = self.remove_outliers(filtered_points, filtered_intensities, nb_neighbors=20, std_ratio=2.0)


                # Criar mensagem PointCloud2 e publicar
                cloud_msg = self.create_pointcloud2_msg(all_points, all_intensities)
                self.publisher.publish(cloud_msg)

                time.sleep(0.1)  # Simula recebimento em tempo real

    def convert_pointcloud2_to_numpy(self, msg):
        """ Converte um PointCloud2 do ROS2 para um array NumPy (x, y, z) e intensidades. """
        point_step = msg.point_step
        data = msg.data
        points = []
        intensities = []

        for i in range(0, len(data), point_step):
            try:
                x, y, z, intensity = struct.unpack_from('ffff', data, i)  # Considerando que a intensidade é um float após z
                points.append([x, y, z])
                intensities.append(intensity)
            except struct.error:
                continue

        return np.array(points), np.array(intensities)

    def create_pointcloud2_msg(self, points, intensities):
        """ Converte um array NumPy para mensagem PointCloud2 com intensidade. """
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"  # Frame fixo para manter a referência global
        msg.height = 1
        msg.width = len(points)
        msg.is_dense = True
        msg.is_bigendian = False
        msg.point_step = 16  # Cada ponto tem 4 floats (x, y, z, intensidade)
        msg.row_step = msg.point_step * msg.width

        # Campos do PointCloud2 (x, y, z, intensidade)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        # Converter array NumPy para bytes
        data_array = np.hstack((points, intensities.reshape(-1, 1)))  # Adicionar intensidade ao final
        msg.data = np.asarray(data_array, dtype=np.float32).tobytes()

        return msg
    

    def apply_downsampling(self, points, intensities, voxel_size=0.05):
        """ Aplica downsampling usando Voxel Grid Filter. """
        if len(points) == 0:
            return points, intensities

        # Criar nuvem de pontos Open3D
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        # Aplicar filtro de voxel
        downsampled_pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

        # Atualizar pontos e intensidades correspondentes
        downsampled_points = np.asarray(downsampled_pcd.points)
        indices = np.random.choice(len(intensities), len(downsampled_points), replace=False)
        downsampled_intensities = intensities[indices]

        return downsampled_points, downsampled_intensities

    def remove_outliers(self, points, intensities, nb_neighbors=20, std_ratio=2.0):
        """ Remove outliers usando Statistical Outlier Removal (SOR). """
        if len(points) == 0:
            return points, intensities

        # Criar nuvem de pontos Open3D
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        # Aplicar remoção de outliers
        filtered_pcd, inlier_indices = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)

        # Atualizar pontos e intensidades correspondentes
        filtered_points = np.asarray(filtered_pcd.points)
        filtered_intensities = intensities[inlier_indices]

        return filtered_points, filtered_intensities

def main():
    rclpy.init()

    # Caminho para o rosbag2 e nome do tópico original
    bag_path = "/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/GESEP_CROS/rosbag2_2025_01_28-09_21_32/rosbag2_2025_01_28-09_21_32_0.db3"
    topic_name = "/unilidar/cloud"
    publish_topic = "/pointcloud_out"  # Novo tópico para visualização no RViz

    node = RosbagPointCloudPublisher(bag_path, topic_name, publish_topic)
    node.read_and_publish()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
