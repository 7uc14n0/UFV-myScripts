import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
import rosbag2_py
import struct
import time
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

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

    def read_and_publish(self):
        """ Lê os dados do rosbag2 e publica no tópico. """
        while self.reader.has_next():
            topic, data, _ = self.reader.read_next()
            if topic == self.topic_name:
                msg = deserialize_message(data, PointCloud2)
                points = self.convert_pointcloud2_to_numpy(msg)

                # Filtrar pontos pela altura Z
                filtered_points = points[(points[:, 2] >= self.z_min) & (points[:, 2] <= self.z_max)]

                # Criar mensagem PointCloud2 e publicar
                cloud_msg = self.create_pointcloud2_msg(filtered_points)
                self.publisher.publish(cloud_msg)

                time.sleep(0.1)  # Simula recebimento em tempo real

    def convert_pointcloud2_to_numpy(self, msg):
        """ Converte um PointCloud2 do ROS2 para um array NumPy (x, y, z). """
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

    def create_pointcloud2_msg(self, points):
        """ Converte um array NumPy para mensagem PointCloud2. """
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"  # Frame fixo para manter a referência global
        msg.height = 1
        msg.width = len(points)
        msg.is_dense = True
        msg.is_bigendian = False
        msg.point_step = 12  # Cada ponto tem 3 floats (4 bytes cada)
        msg.row_step = msg.point_step * msg.width

        # Campos do PointCloud2 (x, y, z)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        # Converter array NumPy para bytes
        msg.data = np.asarray(points, dtype=np.float32).tobytes()

        return msg

def main():
    rclpy.init()

    # Caminho para o rosbag2 e nome do tópico original
    bag_path = "/home/luciano/ws_humble/myScripts/OffLine/ROSBAGS_3D/Volume/rosbag2_2025_04_09-14_47_59/rosbag2_2025_04_09-14_47_59_0.db3"
    topic_name = "/unilidar/cloud"
    publish_topic = "/pointcloud_out"  # Novo tópico para visualização no RViz

    node = RosbagPointCloudPublisher(bag_path, topic_name, publish_topic)
    node.read_and_publish()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
