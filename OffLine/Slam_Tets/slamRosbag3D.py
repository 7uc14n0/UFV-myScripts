import os
import subprocess
import time
import rclpy
from rclpy.node import Node

class SlamFromRosbag(Node):
    def __init__(self):
        super().__init__('slam_from_rosbag')
        
        # Comando para iniciar o rosbag
        rosbag_cmd = ["ros2", "bag", "play", "/home/luciano/rosbag_ws/src/myScripts/OffLine/ROSBAGS_3D/BBT/rosbag2_2025_01_14-15_57_50/rosbag2_2025_01_14-15_57_50_0.db3", "--loop", "--topics", "/unilidar/cloud", "/unilidar/imu"]
        
        # Iniciar o rosbag em segundo plano
        self.get_logger().info('Iniciando rosbag...')
        rosbag_process = subprocess.Popen(rosbag_cmd)

        # Aguardar o rosbag começar
        time.sleep(2)
        
        # Monitorar o rosbag e verificar se SLAM está funcionando
        try:
            while rosbag_process.poll() is None:
                self.get_logger().info("Rosbag está funcionando...")
                time.sleep(1)
        except KeyboardInterrupt:
            self.get_logger().info("Interrompido, fechando...")
            rosbag_process.terminate()

def main(args=None):
    rclpy.init(args=args)
    slam_from_rosbag = SlamFromRosbag()
    rclpy.spin(slam_from_rosbag)
    slam_from_rosbag.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
