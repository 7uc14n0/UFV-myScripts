import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
import tf2_ros
import numpy as np
import matplotlib.pyplot as plt

class SLAMVisualizer(Node):
    def __init__(self):
        super().__init__('slam_visualizer')
        self.subscription_map = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.poses = []  # Lista para armazenar a trajetória do robô
        self.map_data = None
        self.map_info = None

    def map_callback(self, msg):
        """Callback para receber o mapa de ocupação."""
        self.map_data = np.array(msg.data).reshape((msg.info.height, msg.info.width))
        self.map_info = msg.info

    def get_robot_pose(self):
        """Obtém a posição do robô a partir do SLAM (transformação de /map para /base_link)."""
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            self.poses.append((trans.transform.translation.x, trans.transform.translation.y))
        except tf2_ros.LookupException:
            pass

    def run(self):
        """Loop principal para coletar poses e exibir o mapa."""
        rclpy.spin_once(self, timeout_sec=0.1)
        self.get_robot_pose()
        if self.map_data is not None and self.poses:
            self.plot_map_and_trajectory()

    def plot_map_and_trajectory(self):
        """Plota o mapa de ocupação e a trajetória do robô."""
        plt.figure(figsize=(8, 8))
        plt.imshow(self.map_data, cmap='gray', origin='lower')
        trajectory = np.array(self.poses)
        plt.plot(trajectory[:, 0], trajectory[:, 1], 'r-', label='Trajetória')
        plt.legend()
        plt.title("Mapa e Trajetória do Robô")
        plt.xlabel("X (metros)")
        plt.ylabel("Y (metros)")
        plt.show()


def main():
    rclpy.init()
    node = SLAMVisualizer()
    try:
        while rclpy.ok():
            node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
