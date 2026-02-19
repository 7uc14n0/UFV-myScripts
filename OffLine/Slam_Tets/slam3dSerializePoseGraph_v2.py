import rclpy
from rclpy.node import Node
import rosbag2_py
import time
import open3d as o3d
import numpy as np
from sensor_msgs.msg import PointCloud2
from rclpy.qos import QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import SerializePoseGraph

class SLAMProcessor(Node):
    def __init__(self, bag_file):
        super().__init__('slam_processor')
        self.bag_file = bag_file
        
        # Configurar cliente para salvar o mapa
        self.slam_client = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.lidar_publisher = self.create_publisher(PointCloud2, '/unilidar/cloud', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        # Espera o serviço de SLAM ficar disponível
        while not self.slam_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Aguardando o serviço de SLAM Toolbox...')
        
        # Abre o rosbag2
        self.bag = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=self.bag_file, storage_id='sqlite3')
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        self.bag.open(storage_options, converter_options)
        
        # Processar dados do rosbag
        while self.bag.has_next():
            topic, msg, t = self.bag.read_next()
            if topic == '/unilidar/cloud':
                self.get_logger().info(f"Publicando dados do tópico: {topic}")
                self.lidar_publisher.publish(msg)  # Publica para o SLAM Toolbox
                time.sleep(0.5)  # Pequeno delay para não sobrecarregar o processador
        
        # Após processar, salvar o posegraph
        self.save_map()
        
    def save_map(self):
        request = SerializePoseGraph.Request()
        request.filename = '/home/luciano/maps/posegraph_mapCloud'
        future = self.slam_client.call_async(request)

        # Aguarda a chamada assíncrona terminar
        rclpy.spin_until_future_complete(self, future)
        
        # Em vez de usar spin_until_future_complete, use spin_once e verifique o future
        #while rclpy.ok() and not future.done():
            #rclpy.spin_once(self)
    
        if future.result() is not None:
            self.get_logger().info(f"Posegraph salvo com sucesso: {request.filename}")
        else:
            self.get_logger().error("Falha ao salvar o posegraph.")
    
        # Retorna ao programa principal após salvar o posegraph
        self.get_logger().info("Retornando ao programa principal.")

def main(args=None):
    rclpy.init(args=args)
    slam_processor = SLAMProcessor('/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/BBT/rosbag2_2025_02_05-10_20_28/rosbag2_2025_02_05-10_20_28_0.db3')  # Caminho para o rosbag
    rclpy.shutdown()

if __name__ == '__main__':
    main()
