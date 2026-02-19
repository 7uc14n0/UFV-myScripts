import rclpy
from rclpy.node import Node
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from slam_toolbox.srv import SerializePoseGraph
from scipy.spatial.transform import Rotation as R

class LidarTrajectoryEstimator(Node):
    def __init__(self, bag_file):
        super().__init__('lidar_trajectory_estimator')
        self.bag_file = bag_file
        self.slam_client = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

        # Aguarda o serviço ficar disponível
        while not self.slam_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        # Start processing the rosbag2 file
        self.bag = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=self.bag_file, storage_id='sqlite3')
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        self.bag.open(storage_options, converter_options)

        # Loop through messages in the bag
        while self.bag.has_next():
            topic, msg, t = self.bag.read_next()
            if topic == '/unilidar/imu':  # Adjust this topic to match your LiDAR data topic
                self.get_logger().info(f"Received data on topic: {topic}")
                self.process_lidar_data(msg)
            rclpy.spin_once(self)

    def process_lidar_data(self, msg):
        # Process the PointCloud2 message to estimate pose or perform SLAM
        self.get_logger().info("Processing LiDAR data...")
        # For example, generate and save the map (replace with real SLAM logic)
        self.save_map()

    def save_map(self):
        # Chama o serviço serialize_map para salvar o mapa
        request = SerializePoseGraph.Request()
        future = self.slam_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info("Map saved successfully!")
        else:
            self.get_logger().error("Failed to save map.")

def main(args=None):
    rclpy.init(args=args)
    LidarTrajectoryEstimator('/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/BBT/rosbag2_2025_01_14-15_57_50/rosbag2_2025_01_14-15_57_50_0.db3')
    rclpy.shutdown()
if __name__ == '__main__':
    main()
