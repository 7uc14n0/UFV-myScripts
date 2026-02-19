## Este código é um exemplo de como acumular pontos de um LiDAR em tempo real e exibi-los em uma janela 3D usando Open3D.
# em seguida o código idenifica o objeto a ser calculado o volume, segnmenta o objeto e calcula o volume. 
# Ao final, o código exibe a nuvem de pontos acumulada, a caixa delimitadora do objeto identificado, as medidas do objeto 
# e o volume estimado, além disso, exibe o tempo de execução e salva a nuvem acumulada em um arquivo PCD.
# 
import time
import numpy as np
import open3d as o3d
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import struct
import scipy.spatial

start_time = time.time()
class LidarSubscriber(Node):
    def __init__(self):
        super().__init__('python_node')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/unilidar/cloud',
            self.callback,
            10
        )
        self.subscription

        # Definindo os limites do espaço 3D
        self.z_min = 0.5
        self.z_max = 1.45
        self.x_min = -0.5
        self.x_max = 1.5
        self.y_min = -1.5
        self.y_max = 1.5
        self.accumulated_points = []

        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600)
        self.point_cloud = o3d.geometry.PointCloud()
        self.geometry_added = False
        self.vis.get_render_option().point_size = 0.5 # Tamanho do ponto na visualização

    def callback(self, msg):
        new_points = self.convert_pointcloud2_to_numpy(msg)
        new_points = new_points[(new_points[:, 0] >= self.x_min) & (new_points[:, 0] <= self.x_max) &
                                (new_points[:, 1] >= self.y_min) & (new_points[:, 1] <= self.y_max) &
                                (new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]
        self.accumulated_points.extend(new_points)

        self.point_cloud.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))
        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud)
            self.geometry_added = True
        else:
            self.vis.update_geometry(self.point_cloud)
        self.vis.poll_events()
        self.vis.update_renderer()

    def convert_pointcloud2_to_numpy(self, msg):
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
    
    def detect_and_segment_object(self):       
       # Função para calcular volume via Convex Hull
       def calcular_volume_ransac(pcd, distance_threshold=0.01, ransac_n=3, num_iterations=1000):
            planos_info = []
            resto = pcd

            for _ in range(3):
                if len(resto.points) < 50:
                    break

                plane_model, inliers = resto.segment_plane(
                    distance_threshold=distance_threshold,
                    ransac_n=ransac_n,
                    num_iterations=num_iterations
                )
                [a, b, c, d] = plane_model
                normal = np.array([a, b, c])
                normal = normal / np.linalg.norm(normal)

                inlier_cloud = resto.select_by_index(inliers)
                bbox = inlier_cloud.get_oriented_bounding_box()
                extent = bbox.extent

                planos_info.append({
                    "normal": normal,
                    "extent": extent,
                    "cloud": inlier_cloud
                })

                resto = resto.select_by_index(inliers, invert=True)

            if len(planos_info) < 2:
                raise ValueError("Não foi possível detectar planos suficientes para estimar o volume.")

            # Identificar plano horizontal (topo/base)
            plano_horizontal = max(planos_info, key=lambda p: abs(np.dot(p["normal"], [0, 0, 1])))
            largura, profundidade = sorted(plano_horizontal["extent"][:2], reverse=True)  # X e Y

            # Identificar plano vertical mais alto (altura)
            plano_vertical = max(planos_info, key=lambda p: p["extent"][2])  # Maior altura (Z)
            altura = plano_vertical["extent"][2]

            volume = largura * profundidade * altura

            print("\nDimensões estimadas via RANSAC:")
            print(f"Largura (X): {largura:.3f} m | Profundidade (Y): {profundidade:.3f} m | Altura (Z): {altura:.3f} m")
            print(f"Volume total estimado: {volume:.6f} m³")

            return volume

       #------------------------------------------------------------------------------------
       # Iniciar detecção e segmentação do objeto
       print("Iniciando detecção do objeto completo com bounding box...")
       # Criar nuvem de pontos
       pcd = o3d.geometry.PointCloud()
       pcd.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

       # Filtro: downsampling com voxel grid
       #voxel_size = 0.017 # densidade da nuvem entre 0.005 a 0.02 (fora disso não ficou bom)
       #pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

       # Filtro: remoção de outliers
       #pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=50, std_ratio=0.5)

       # Estimar normais da nuvem de pontos
       #pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))
       #pcd.orient_normals_consistent_tangent_plane(k=30)

       # DBSCAN para segmentação em clusters
       labels = np.array(pcd.cluster_dbscan(eps=0.05, min_points=30, print_progress=False))
       max_label = labels.max()
       print(f"{max_label + 1} clusters encontrados.")

       if max_label < 0:
           print("Nenhum cluster encontrado.")
           return

       clusters = []
       centers = []

       for i in range(max_label + 1):
           indices = np.where(labels == i)[0]
           cluster_points = np.asarray(pcd.points)[indices]
           if len(cluster_points) >= 100: #500 # tamanho mínimo do cluster
               clusters.append(cluster_points)
               centers.append(np.mean(cluster_points, axis=0))

       if not clusters:
           print("Nenhum cluster com tamanho suficiente.")
           return

       # Encontrar o maior cluster
       cluster_sizes = [len(c) for c in clusters]
       largest_idx = np.argmax(cluster_sizes)
       largest_center = centers[largest_idx]

       # Combinar clusters próximos do maior
       merged_points = clusters[largest_idx]
       for i, cluster in enumerate(clusters):
           if i == largest_idx:
               continue
           dist = np.linalg.norm(np.array(centers[i]) - np.array(largest_center))
           if dist < 0.2:  # tolerância de proximidade (ajustável)
               merged_points = np.vstack((merged_points, cluster))

       print(f"Objeto identificado com {merged_points.shape[0]} pontos.")

       # Finalizar tempo de execução
       end_time = time.time()
       elapsed_time = end_time - start_time
       print(f"Tempo total de execução: {elapsed_time:.2f} segundos")

       # Salvar nuvem de pontos acumulada em arquivo PCD
       # caminho para salvar o arquivo PCD
       pcd_path = "/home/PCDs/nuvem_acumulada.pcd"
       o3d.io.write_point_cloud(pcd_path, pcd)
       print("Nuvem de pontos acumulada salva em 'nuvem_acumulada.pcd'.")
    
       # Após obter merged_points (substituir a parte da OBB):
       object_pcd = o3d.geometry.PointCloud()
       object_pcd.points = o3d.utility.Vector3dVector(merged_points)
        
       # Calcular volume com voxelização
       try:
            volume = calcular_volume_ransac(object_pcd)
            print(f"Volume calculado (RANSAC): {volume:.4f} m³")
       except ValueError as e:
            print(f"Erro: {str(e)}")

       # Visualização
       sensor_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
       o3d.visualization.draw_geometries(
            [object_pcd, sensor_frame],
            window_name="Objeto com Voxelização",
            width=800,
            height=600
        )


def main():
   
    rclpy.init()
    node = LidarSubscriber()
    start_time = time.time()
    tmax = 4 # Tempo de aquisição: 0.25 melhor (mais preciso), 0.3 s (default) 90 s(capta a caixa toda)

    while (time.time() - start_time) < tmax:
        rclpy.spin_once(node, timeout_sec=0.1)

    # Após tempo de coleta, detectar e segmentar o objeto
    node.detect_and_segment_object()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

