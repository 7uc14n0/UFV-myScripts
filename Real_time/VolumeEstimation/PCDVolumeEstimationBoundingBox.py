## Este código é um exemplo de como acumular pontos de um LiDAR em tempo real e exibi-los em uma janela 3D usando Open3D.
# em seguida o código idenifica o objeto a ser calculado o volume
import time
import numpy as np
import open3d as o3d
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import struct
from sklearn.neighbors import KDTree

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
        self.z_max = 1.6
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
       # Função para calcular dimensões e volume do OBB
       def calcular_dimensoes_e_volume(obb):
            
            heightSensorGround = 1.55  # self.z_max - Altura do sensor em relação ao chão

            # Calcular a altura do objeto em relação ao sensor
            z_values = np.asarray(pcd.points)[:, 2]
            objectTop = np.percentile(z_values, 5)
            heightObject = heightSensorGround - objectTop - 0.10  # 10 cm da base/plataforma
            heightObject = max(0.01, heightObject)  # Garante valor positivo mínimo
            print(f"Altura estimada do objeto: {heightObject:.3f} m")

            # Obter extensão do OBB e sua matriz de rotação (eixos locais)
            extent = obb.extent              # Vetores de dimensão [eixo0, eixo1, eixo2]
            R = obb.R                        # Matriz de rotação 3x3 dos eixos locais da OBB
            z_axis = R[:, 2]                 # Eixo Z local do OBB (direção vertical do objeto)

            # Identificar qual componente do 'extent' está alinhado com o eixo Z global
            z_global = np.array([0, 0, 1])
            dot_products = np.abs(np.dot(R.T, z_global))  # Projeção de cada eixo do OBB no eixo Z global
            z_index = np.argmax(dot_products)             # Índice do eixo mais alinhado com o Z global

            # Índices restantes são do plano horizontal
            xy_indices = [i for i in range(3) if i != z_index]

            # Ordenar os dois eixos restantes como largura (menor) e comprimento (maior)
            largura = min(extent[xy_indices[0]], extent[xy_indices[1]])
            comprimento = max(extent[xy_indices[0]], extent[xy_indices[1]])
            altura = heightObject  # Recalculada com base na diferença sensor-topo

            # Cálculo do volume
            volume = largura * comprimento * altura

            # Exibir resultados
            print(f"Volume estimado do OBB: {obb.volume():.3f} m³")
            print("\nDimensões do objeto identificado:")
            print(f" Comprimento: {comprimento:.3f} m")
            print(f" Largura:     {largura:.3f} m")
            print(f" Altura:      {altura:.3f} m")
            print(f" Volume:      {volume:.6f} m³\n")

            # Criar nova OBB estendida até o chão
            novo_extent = np.array([comprimento, largura, altura])

            # Novo centro deslocado para baixo
            novo_center = obb.center.copy()
            novo_center -= obb.R[:, z_index] * ((altura - obb.extent[z_index]) / 2)

            # Criar nova OBB com a mesma orientação
            obb_corrigida = o3d.geometry.OrientedBoundingBox(novo_center,obb.R, novo_extent)

            return obb_corrigida  # retorna para ser desenhada no visualizador
       ##--------------------------------------------------------------------
       # Função para criar eixos de referência no bounding box
       def create_axis_lines(origin, rotation, size=0.2):
            """
            Cria vetores coloridos representando os eixos X, Y e Z locais do OBB.
            """
            lines = []
            colors = []

            # Eixos locais como vetores (colunas da matriz de rotação)
            axes = ['X', 'Y', 'Z']
            base_colors = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]  # RGB para X,Y,Z

            for i in range(3):
                start = origin
                end = origin + rotation[:, i] * size
                lines.append([start, end])
                colors.append(base_colors[i])

            # Criar geometria de linhas
            line_points = []
            line_indices = []
            for i, (start, end) in enumerate(lines):
                idx = len(line_points)
                line_points.append(start)
                line_points.append(end)
                line_indices.append([idx, idx + 1])

            line_set = o3d.geometry.LineSet()
            line_set.points = o3d.utility.Vector3dVector(np.array(line_points))
            line_set.lines = o3d.utility.Vector2iVector(line_indices)
            line_set.colors = o3d.utility.Vector3dVector(colors)
            return line_set
       #------------------------------------------------------------------------------------
       ## Função para interpolar a nuvem de pontos
       def interpolate_using_kdtree(pcd, k=30, radius=0.05):
            """
            Função para interpolação da nuvem de pontos usando KD-Tree.
            
            Args:
            - pcd: A nuvem de pontos (PointCloud) após voxelização.
            - k: Número de vizinhos a serem considerados para interpolação.
            - radius: Raio máximo para considerar os vizinhos (caso seja usado KDTree com raio).
            
            Returns:
            - pcd_interpolated: A nuvem de pontos interpolada.
            """
            
            # Converter a nuvem de pontos para um array numpy
            points = np.asarray(pcd.points)

            # Criar o KDTree com os pontos da nuvem
            kdtree = KDTree(points)

            interpolated_points = []

            # Para cada ponto da nuvem, encontrar os k vizinhos mais próximos e calcular a média
            for point in points:
                # Buscar os k vizinhos mais próximos
                dist, indices = kdtree.query([point], k=k)
                
                # Calcular a média ponderada dos vizinhos
                neighbors = points[indices[0]]
                weights = 1 / (dist[0] + 1e-6)  # Evitar divisão por zero
                weighted_mean = np.average(neighbors, axis=0, weights=weights)
                
                interpolated_points.append(weighted_mean)
            
            # Converter a lista de pontos interpolados para uma nova nuvem de pontos
            pcd_interpolated = o3d.geometry.PointCloud()
            pcd_interpolated.points = o3d.utility.Vector3dVector(np.array(interpolated_points))

            return pcd_interpolated
       #------------------------------------------------------------------------------------
       # Iniciar detecção e segmentação do objeto
       print("Iniciando detecção do objeto completo com bounding box...")
       # Criar nuvem de pontos
       pcd = o3d.geometry.PointCloud()
       pcd.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

       # Filtro: downsampling com voxel grid
       voxel_size = 0.008 # densidade da nuvem entre 0.005 a 0.02 (fora disso não ficou bom)
       pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

       # Filtro: remoção de outliers
       pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=50, std_ratio=0.5)

       # Estimar normais da nuvem de pontos
       #pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))
       #pcd.orient_normals_consistent_tangent_plane(k=10)

       '''# Remover o plano do chão com RANSAC
       plane_model, inliers = pcd.segment_plane(distance_threshold=0.0015,
                                                ransac_n=3,
                                                num_iterations=1500)
       pcd = pcd.select_by_index(inliers, invert=True)

       # Interpolação leve usando voxelização
       voxel_size = 0.01  # Ajuste conforme a densidade da sua nuvem
       voxel_grid = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd, voxel_size=voxel_size)

       # Converter os centros dos voxels de volta para uma nova nuvem de pontos
       interpolated_points = [voxel.grid_index * voxel_size + voxel_grid.origin for voxel in voxel_grid.get_voxels()]
       pcd = o3d.geometry.PointCloud()
       pcd.points = o3d.utility.Vector3dVector(interpolated_points)

       #Reestimar normais na nova nuvem voxelizada
       pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))
       pcd.orient_normals_consistent_tangent_plane(k=30)

       # Interpolação usando KD-Tree após voxelização
       pcd_interpolated = interpolate_using_kdtree(pcd)

       # Reestimar normais após interpolação com KDTree
       pcd_interpolated.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))
       pcd_interpolated.orient_normals_consistent_tangent_plane(k=30)'''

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

       # Criar ponto de nuvem e OBB
       object_pcd = o3d.geometry.PointCloud()
       object_pcd.points = o3d.utility.Vector3dVector(merged_points)

       obb = object_pcd.get_minimal_oriented_bounding_box() # Caixa delimitadora mínima
       #obb = object_pcd.get_axis_aligned_bounding_box() # Caixa delimitadora alinhada ao eixo 0não funcionou bem)
       obb.color = (1, 0, 0)
       
       # Calcular dimensões e volume
       obbUpdte = calcular_dimensoes_e_volume(obb)
       obbUpdte.color = (1, 0, 0)  # Cor da OBB atualizada

       obb_axes = create_axis_lines(origin=obbUpdte.center, rotation=obbUpdte.R, size=0.2) # Eixos de referência caixa atualizada
       #obb_axes = create_axis_lines(origin=obb.center, rotation=obb.R, size=0.2) # Eixos de referência caixa OBB original

       # Criar eixos de referência
       sensor_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2, origin=[0, 0, 0])
       #object_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2, origin=obb.center)

       # Finalizar tempo de execução
       end_time = time.time()
       elapsed_time = end_time - start_time
       print(f"Tempo total de execução: {elapsed_time:.2f} segundos")

       # Visualizar cena com OBB e eixos
       o3d.visualization.draw_geometries(
               [pcd, obbUpdte, sensor_frame, obb_axes],
               window_name="Objeto identificado com OBB e eixos locais",
               width=800,
               height=600
           )

       
def main():
   
    rclpy.init()
    node = LidarSubscriber()
    start_time = time.time()
    tmax = 0.3 # Tempo de aquisição: 0.25 melhor (mais preciso), 0.3 s (default) 90 s(capta a caixa toda)

    while (time.time() - start_time) < tmax:
        rclpy.spin_once(node, timeout_sec=0.1)

    # Após tempo de coleta, detectar e segmentar o objeto
    node.detect_and_segment_object()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

