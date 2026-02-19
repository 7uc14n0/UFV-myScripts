import numpy as np
import rclpy
from rclpy.node import Node
import rosbag2_py
from sensor_msgs.msg import PointCloud2
import sensor_msgs.msg._point_cloud2 as pc2
from nav_msgs.msg import Odometry
import tf_transformations as tf
from slam_toolbox.srv import SerializePoseGraph
from scipy.spatial.transform import Rotation as R

class LidarTrajectoryEstimator(Node):
    def __init__(self, bag_file):
        super().__init__('lidar_trajectory_estimator')
        self.bag_file = bag_file
        self.trajectory = []
        self.slam_client = self.create_client(SerializePoseGraph, 'serialize_pose_graph')
        while not self.slam_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.process_bag()
    
    def process_bag(self):
        reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=self.bag_file, storage_id='sqlite3')
        converter_options = rosbag2_py.ConverterOptions()
        reader.open(storage_options, converter_options)
        topic_types = reader.get_all_topics_and_types()
        
        lidar_topic = '/unilidar/cloud'
        
        while reader.has_next():
            topic, msg, t = reader.read_next()
            if topic == lidar_topic:
                self.process_lidar_data(msg)
        
    def process_lidar_data(self, msg):
        # Converter mensagem PointCloud2 para array numpy
        points = np.array(list(pc2.read_points(msg, field_names=("x", "y"), skip_nans=True)))
        if points.size == 0:
            return
        
        # Calcular distâncias e ângulos
        ranges = np.linalg.norm(points, axis=1)
        angles = np.arctan2(points[:, 1], points[:, 0])
        scan = np.column_stack((ranges, angles))
        
        # Atualizar SLAM
        self.slam.add_scan(scan)
        
        # Obter a última pose estimada pelo SLAM
        pose2D = self.slam.get_latest_pose()
        quaternion = tf.quaternion_from_euler(0, 0, pose2D[2])
        pose3D = [pose2D[0], pose2D[1], 0, *quaternion]
        
        # Atualizar trajetória
        self.trajectory.append(pose3D)
        
    def get_trajectory(self):
        return np.array(self.trajectory)
    
if __name__ == '__main__':
    rclpy.init()
    bag_file = '/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS 3D/BBT/rosbag2_2025_01_14-15_57_50/rosbag2_2025_01_14-15_57_50_0.db3'
    node = LidarTrajectoryEstimator(bag_file)
    trajectory = node.get_trajectory()
    np.savetxt("trajectory.csv", trajectory, delimiter=",")
    rclpy.shutdown()
