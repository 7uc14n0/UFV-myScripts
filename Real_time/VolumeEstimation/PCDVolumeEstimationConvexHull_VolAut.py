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
from sklearn.neighbors import KDTree
import scipy.spatial
from pathlib import Path    # Importando Path da biblioteca pathlib para manipulação de caminhos de arquivos
import csv  # Importando a biblioteca csv para manipulação de arquivos CSV
import os # Importando a biblioteca os para manipulação de arquivos e diretórios

start_time = 0   # Iniciando o cronômetro para medir o tempo de execução
# Variáveis globais para controle de tentativas e sucesso
tests = 0 # Contador de testes de coleta de dados do LiDAR
testsOk = 0 # Contador de testes bem-sucedidos
volume_hist = []  # Lista para armazenar volumes históricos para estabilização
endReadSensor = False  # Variável para indicar se a leitura do sensor foi concluída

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
        self.z_min = 0.1
        self.z_max = 1.5
        self.x_min = -0.5
        self.x_max = 2.5
        self.y_min = -1.5
        self.y_max = 1.5
        self.accumulated_points = []

        # Volume padrão para comparação
        self.volumeStandard = 0.064500 # Volume padrão em m³ (ajustável conforme necessário)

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

       def corrigir_inclinacao_sensor(pcd, angulo_graus=-0.5, eixo='z'):
            angulo_rad = np.deg2rad(angulo_graus)

            if eixo == 'x':
                R = pcd.get_rotation_matrix_from_xyz((angulo_rad, 0, 0))
            elif eixo == 'y':
                R = pcd.get_rotation_matrix_from_xyz((0, angulo_rad, 0))
            elif eixo == 'z':
                R = pcd.get_rotation_matrix_from_xyz((0, 0, angulo_rad))
            else:
                raise ValueError("Eixo inválido. Use 'x', 'y' ou 'z'.")

            # Aplica a rotação à nuvem de pontos
            pcd.rotate(R, center=(0, 0, 0))
            return pcd

       def volume_estabilizou(volume_atual, volume_hist):
            """
            Verifica se o volume estimado estabilizou com base na variação das últimas leituras.

            Parâmetros:
            - volume_atual: float - volume calculado na iteração atual.
            - volume_hist: list[float] - lista com os últimos volumes registrados.
            - janela: int - número de volumes consecutivos a considerar para verificação.
            - delta_thresh: float - variação máxima permitida entre volumes consecutivos (em m³).

            Retorno:
            - (bool): True se o volume estabilizou, False caso contrário.
            """
            janela = 3  # Número de volumes consecutivos a considerar
            delta_thresh = 0.0015  # Variação máxima permitida entre volumes
            # Adiciona o volume atual ao histórico
            volume_hist.append(volume_atual)

            # Mantém o histórico limitado ao tamanho da janela
            if len(volume_hist) > janela:
                volume_hist.pop(0)

            # Se ainda não temos histórico suficiente, não estabilizou
            if len(volume_hist) < janela:
                return False

            # Verifica as variações entre volumes consecutivos
            variacoes = [abs(volume_hist[i] - volume_hist[i - 1]) for i in range(1, janela)]
            
            # Se todas as variações estão dentro do limite, consideramos estabilizado
            if all(v < delta_thresh for v in variacoes):
                return True

            return False

             # Função para calcular volume via Convex Hull
       def calcular_volume_convex_hull(pcd, heightSensorGround=1.55):
            #pcd_corrigido = corrigir_inclinacao_sensor(pcd, angulo_graus=-0.1, eixo='x')
            volume = 0.0
            lengthObject = 0.0
            widthObject = 0.0
            heightObject = 0.0

            # Calcular altura do objeto
            z_values = np.asarray(pcd.points)[:, 2] # Valores de z da nuvem de pontos
            objectTop = np.percentile(z_values, 5) # 5% dos pontos mais próximos do sensor (ou topo do objeto)
            heightObject = heightSensorGround - objectTop - 0.10 # 10 cm de tolerância para o chão (ajustável conforme necessário)
            heightObject = max(0.01, heightObject) # Garantir que a altura não seja negativa ou zero

            # 1. Criar Convex Hull 2D (projeção XY)
            xy_points = np.asarray(pcd.points)[:, :2] # Extrai o plano XY
            hull_2d = scipy.spatial.ConvexHull(xy_points) # Cria Convex Hull 2D (polígono que envolve plano XY)    
                         
            # 2. Une os dois conjuntos de pontos (superior e inferior) para formar a "caixa" do objeto.
            lower_verts = np.hstack([xy_points, np.full((len(xy_points), 1), objectTop)]) # Parte inferior 
            upper_verts = np.hstack([xy_points, np.full((len(xy_points), 1), objectTop + heightObject)]) # Parte superior
            all_verts = np.vstack([lower_verts, upper_verts]) # Combinar vértices inferiores e superiores para formar a caixa 3D
            
            # -------------3. Criar faces triangulares QUE ENVOLVEM O OBJETO-------------------
            faces = [] # Lista para armazenar as faces triangulares
            n = len(hull_2d.vertices) # Número de vértices do Convex Hull 2D

            # Conecta os pontos da base e do topo para formar faces triangulares laterais
            for i in range(n):
                j = (i + 1) % n # Índice do próximo vértice, garantindo que seja cíclico divido por n para evitar erro de índice
                v0 = hull_2d.vertices[i] # Índice do vértice atual
                v1 = hull_2d.vertices[j] # Índice do próximo vértice
                v2 = v0 + len(xy_points) # Índice do vértice correspondente na parte superior
                v3 = v1 + len(xy_points) # Índice do próximo vértice na parte superior

                faces.append([v0, v1, v2])  # Triângulo inferior da face lateral
                faces.append([v1, v3, v2])  # Triângulo superior da face lateral

            # Faces da base (usando centroide + triângulos), projeta o topo  na base
            base_center_index = len(all_verts) # Índice do centroide da base
            base_center = np.mean(lower_verts[hull_2d.vertices], axis=0) # Centroide da base
            all_verts = np.vstack([all_verts, base_center]) # Adiciona o centroide à lista de vértices

            # Adiciona faces triangulares da base
            for i in range(n):
                j = (i + 1) % n # Índice do próximo vértice, garantindo que seja cíclico
                v0 = hull_2d.vertices[i] # Índice do vértice atual
                v1 = hull_2d.vertices[j] # Índice do próximo vértice
                faces.append([v0, v1, base_center_index]) # Triângulo da base

            # Faces do topo (com centroide também)
            top_center_index = len(all_verts) # Índice do centroide do topo
            top_center = np.mean(upper_verts[hull_2d.vertices], axis=0) # Centroide do topo
            all_verts = np.vstack([all_verts, top_center])  # Adiciona o centroide do topo à lista de vértices

            # Adiciona faces triangulares do topo
            for i in range(n):
                j = (i + 1) % n # Índice do próximo vértice, garantindo que seja cíclico
                v0 = hull_2d.vertices[i] + len(xy_points) # Índice do vértice atual na parte superior
                v1 = hull_2d.vertices[j] + len(xy_points) # Índice do próximo vértice na parte superior
                faces.append([v0, v1, top_center_index]) # Triângulo do topo
            # ------------------------------------------------------------------------------------

            # Tente verificar se todas as faces têm exatamente 3 vértices
            # se sim, converter para array numpy garantindo formato correto, isso garante que o Convex Hull seja bem formado
            try:
                if any(len(face) != 3 for face in faces):
                    raise ValueError("Todas as faces devem ter exatamente 3 vértices")
                faces_array = np.array(faces, dtype=np.int32) # Converte para array numpy
            # exceção se alguma face não tiver 3 vértices, imprimir faces inválidas, isso pode ocorrer se o Convex Hull não for bem formado
            except Exception as e:
                print(f"Erro na conversão das faces: {e}")
                for face in faces:
                    if len(face) != 3:
                        print(f"Face inválida: {face}")
                        break
                raise

            # 5. Criar malha do Convex Hull para visualização da caixa 3D
            hull_mesh = o3d.geometry.TriangleMesh() # Cria uma malha vazia
            hull_mesh.vertices = o3d.utility.Vector3dVector(all_verts) # Define os vértices da malha
            hull_mesh.triangles = o3d.utility.Vector3iVector(faces_array) # Define as faces triangulares da malha
            hull_mesh.compute_vertex_normals() # Calcula as normais dos vértices para iluminação correta

            # 6. Calcular volume estimado (base * altura)
            area_base = hull_2d.volume  # no plano XY
            volume = area_base * heightObject # Volume total (área da base * altura do objeto)

            # calcular comprimento e largura do objeto. Comprimento é a maior dimensão e largura é a menor dimensão
            widthObject = np.max(xy_points[hull_2d.vertices, 0]) - np.min(xy_points[hull_2d.vertices, 0]) # largura, diferença entre os valores máximos e mínimos de x
            lengthObject = np.max(xy_points[hull_2d.vertices, 1]) - np.min(xy_points[hull_2d.vertices, 1]) # comprimento, diferença entre os valores máximos e mínimos de y
            if widthObject > lengthObject:
                widthObject, lengthObject = lengthObject, widthObject

            print(f"\nDimensões do objeto:")
            print(f"Comprimento: {lengthObject:.3f} m | Largura: {widthObject:.3f} m | Altura: {heightObject:.3f} m")

            print(f"\nDimensões (Convex Hull):")
            print(f"Área base: {area_base:.3f} m² | Altura: {heightObject:.3f} m")
            print(f"Volume total: {volume:.6f} m³")

            return hull_mesh, volume, lengthObject, widthObject, heightObject # Retorna a malha do Convex Hull e as dimensões do objeto
       #------------------------------------------------------------------------------------
       # Iniciar detecção e segmentação do objeto
       global testsOk, start_time, volume_hist, endReadSensor  # Indica que será usado a variável global
       volume = 0.0
       lengthObject = 0.0
       widthObject = 0.0
       heightObject = 0.0
       print("Iniciando detecção do objeto completo com ConvexHull..")
       # Criar nuvem de pontos
       pcd = o3d.geometry.PointCloud()
       pcd.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

       # Filtro: downsampling com voxel grid
       voxel_size = 0.015 # densidade da nuvem entre 0.005 a 0.02 (fora disso não ficou bom)
       pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

       # Filtro: remoção de outliers
       pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=50, std_ratio=0.5)

       # Executar RANSAC
       plane_model, inliers = pcd.segment_plane(distance_threshold=0.008,
                                        ransac_n=3,
                                        num_iterations=2000)

       # Selecionar apenas os pontos inliers (bem ajustados ao plano)
       pcd = pcd.select_by_index(inliers)

       # Estimar normais da nuvem de pontos
       pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))
       pcd.orient_normals_consistent_tangent_plane(k=30)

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
 
       # Após obter merged_points (substituir a parte da OBB):
       object_pcd = o3d.geometry.PointCloud()
       object_pcd.points = o3d.utility.Vector3dVector(merged_points)
        
       # Calcular Convex Hull
       hull_mesh, volume, lengthObject, widthObject, heightObject = calcular_volume_convex_hull(object_pcd)
       hull_mesh.paint_uniform_color([0, 0.5, 0.8])  # Azul esverdeado
       # verificar se o volume estabilizou
       if volume_estabilizou(volume, volume_hist):
            print("Volume estabilizado. Prosseguindo com o cálculo e salvamento.")
            endReadSensor = True
       # Salvar nuvem de pontos acumulada
       if endReadSensor:
            if ((volume >= (self.volumeStandard - 0.005)) and (volume <= (self.volumeStandard + 0.005))):
                print("Tentativa bem-sucedida! Volume dentro do padrão.") 
                testsOk += 1  # incrementa o contador
                # Criação do diretório (só precisa ser feito uma vez)
                output_dir = Path.home() / "PCDs/ConvexHullVolume/OutrosTestes/Teste_1_P1" # Define o diretório de saída
                output_dir.mkdir(parents=True, exist_ok=True)

                # Adiciona o número da tentativa nos nomes dos arquivos
                num = testsOk  # Número da tentativa bem-sucedida
                # Caminhos para salvar os arquivos
                pcd_path = output_dir / f"nuvem_acumulada_{num}.pcd"
                hull_mesh_path = output_dir / f"hull_mesh_{num}.ply"
            
                #obb_path = output_dir / f"obb_{num}.ply"
                csv_path = output_dir / f"resultado_volume_{num}.csv"

                # Salvar nuvem de pontos e OBB
                o3d.io.write_triangle_mesh(str(hull_mesh_path), hull_mesh)
                o3d.io.write_point_cloud(str(pcd_path), pcd)
                print(f"Nuvem de pontos acumulada salva em '{pcd_path}'.")

                #o3d.io.write_triangle_mesh(str(obb_path), obb_solida)
                #print(f"OBB salva em '{obb_path}'.")

                # Dados a salvar
                dados = {
                           
                            "Comprimento (m)": round(lengthObject, 3),
                            "Largura (m)": round(widthObject, 3),
                            "Altura (m)": round(heightObject, 3),
                            "Volume calculado (m³)": round(volume, 6),
                            "Tempo de execução": round(elapsed_time, 2)
                        }

                # Salvar CSV individual para cada tentativa
                with open(csv_path, mode='w', newline='') as csvfile:
                            writer = csv.DictWriter(csvfile, fieldnames=dados.keys())
                            writer.writeheader()
                            writer.writerow(dados)

                print(f"Resultados salvos em: {csv_path}")

                # Visualização
                sensor_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
                o3d.visualization.draw_geometries(
                    [object_pcd, hull_mesh, sensor_frame],
                    window_name="Objeto com Convex Hull",
                    width=800,
                    height=600
                )

def main():

    global tests, testsOk, start_time, volume_hist, endReadSensor  # Indica que será usado as variáveis globais
    tmax = 5 # Tempo de aquisição: 2 melhor (mais preciso), 0.3 s (default) 90 s(capta a caixa toda)
    # Inicio das tentativas de coletas de dados do LiDAR
    print("Iniciando coleta de dados do LiDAR...")
    # Loop de coleta de dados
    while tests < 5:  # Tenta até encontrar 10 tentativas bem-sucedidas
        rclpy.init()
        node = LidarSubscriber()
        start_time = time.time()    # Reinicia o cronômetro para a próxima tentativa
        while ((time.time() - start_time) < tmax) and not endReadSensor:
            rclpy.spin_once(node, timeout_sec=0.1) 
            # Após tempo de coleta, detectar e segmentar o objeto
            node.detect_and_segment_object()
            time.sleep(0.1)  # Pausa para evitar sobrecarga de CPU
        tests += 1
        # Finaliza o nó do ROS
        node.destroy_node()
        rclpy.shutdown()
        time.sleep(1)  # Pausa de 1 segundo entre as tentativas
        print(f"Tentativa {tests} concluída.")
        endReadSensor = False
        # Verifica se foram feitas 3 tentativas bem-sucedidas        
        if testsOk == 3:
            print("Foram registradas 3 tentativas bem-sucedidas. Encerrando o programa.")
            break
    

if __name__ == '__main__':
    main()

