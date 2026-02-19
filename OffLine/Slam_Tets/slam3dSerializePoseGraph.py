import rclpy
from rclpy.node import Node
import rosbag2_py
from slam_toolbox.srv import SerializePoseGraph
from sensor_msgs.msg import PointCloud2
import open3d as o3d

class LidarTrajectoryEstimator(Node):
    def __init__(self, bag_file):
        super().__init__('lidar_trajectory_estimator')
        self.bag_file = bag_file
        self.slam_client = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

        # Aguarda o serviço ficar disponível
        while not self.slam_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available, waiting again...')

        # Inicia o processamento do arquivo rosbag2
        self.bag = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=self.bag_file, storage_id='sqlite3')
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        self.bag.open(storage_options, converter_options)

        # Processa as mensagens do rosbag
        while self.bag.has_next():
            topic, msg, t = self.bag.read_next()
            if topic == '/unilidar/cloud':  # Ajuste este tópico para o seu dado LiDAR
                self.get_logger().info(f"Received data on topic: {topic}")
                self.process_lidar_data(msg)
            #rclpy.spin_once(self)

    def process_lidar_data(self, msg):
        # Processa os dados LiDAR (substitua com a lógica do seu SLAM)
        self.get_logger().info("Processing LiDAR data...")
        # Exemplo de lógica para salvar o mapa (modifique conforme necessário)
        self.save_map()

    def save_map(self):
        # Chama o serviço SerializePoseGraph para salvar o mapa serializado
        request = SerializePoseGraph.Request()
        request.filename = '/home/luciano/maps/posegraph_mapCloud.posegraph'  # Defina o caminho e nome do arquivo
        future = self.slam_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(f"Posegraph saved successfully to {request.filename}")
        else:
            self.get_logger().error("Failed to save posegraph.")

def main(args=None):
    rclpy.init(args=args)
    LidarTrajectoryEstimator('/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/BBT/rosbag2_2025_01_14-15_57_50/rosbag2_2025_01_14-15_57_50_0.db3')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
