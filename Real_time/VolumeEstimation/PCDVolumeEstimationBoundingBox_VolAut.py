"""
Este código acumula  a nuvem de pontos de um LiDAR em tempo real e exibi-os em uma janela 3D usando Open3D.
em seguida o código idenifica o objeto a ser calculado o volume, segnmenta o objeto e calcula o volume. 
Ao final, o código exibe a nuvem de pontos acumulada, a caixa delimitadora do objeto identificado, as medidas do objeto 
e o volume estimado, além disso, exibe o tempo de execução e salva a nuvem acumulada em um arquivo PCD.
"""
import time # Importando a biblioteca time para medir o tempo de execução
import numpy as np # Importando a biblioteca NumPy para manipulação de arrays
import open3d as o3d    # Importando a biblioteca Open3D para visualização e manipulação de nuvens de pontos
import rclpy # Importando a biblioteca rclpy para trabalhar com ROS 2
from rclpy.node import Node # Importando a classe Node do rclpy para criar um nó ROS
from sensor_msgs.msg import PointCloud2 # Importando a mensagem PointCloud2 do ROS para lidar com nuvens de pontos
import struct   # Importando a biblioteca struct para desempacotar dados binários
from pathlib import Path    # Importando Path da biblioteca pathlib para manipulação de caminhos de arquivos
import csv  # Importando a biblioteca csv para manipulação de arquivos CSV
import os # Importando a biblioteca os para manipulação de arquivos e diretórios

start_time = 0   # Iniciando o cronômetro para medir o tempo de execução
# Variáveis globais para controle de tentativas e sucesso
tests = 0 # Contador de testes de coleta de dados do LiDAR
testsOk = 0 # Contador de testes bem-sucedidos
bb_hist = []  # Histórico de bounding box para verificar estabilização
cluster_size_history = []   # Lista para armazenar o tamanho dos clusters encontrados
endReadSensor = False

# Classe principal do nó ROS que assina a mensagem PointCloud2
class LidarSubscriber(Node):
    # Inicialização do nó ROS, 
    def __init__(self):
        super().__init__('python_node') # Nome do nó ROS
        # cria e se nscreve no tópico (tipo de mensagem, tópico, função a ser chamada , tamanho da fila)
        self.subscription = self.create_subscription(
            PointCloud2,
            '/unilidar/cloud',
            self.callback,
            10
        )

        self.subscription # Variável de assinatura do tópico, necessária para manter a assinatura ativa

        # Definindo os limites do espaço 3D a partir do qual os pontos serão considerados
        self.z_min = 0.5    # Altura mínima dos pontos
        self.z_max = 1.5    # Altura máxima dos pontos
        self.x_min = -0.5   # Limite mínimo do eixo X 
        self.x_max = 1.5    # Limite máximo do eixo X
        self.y_min = -1.5   # Limite mínimo do eixo Y
        self.y_max = 1.5    # Limite máximo do eixo Y

        self.accumulated_points = []    # Lista para acumular os pontos recebidos do LiDAR

        # Volume padrão para comparação
        self.volumeStandard = 0.064452# Volume padrão em m³ (ajustável conforme necessário)

        # Inicializando o visualizador Open3D
        self.vis = o3d.visualization.Visualizer() # Cria uma instância do visualizador Open3D
        self.vis.create_window("Occupancy Grid 3D", width=800, height=600) # Cria uma janela para visualização 3D
        self.point_cloud = o3d.geometry.PointCloud() # Cria uma nuvem de pontos vazia
        self.geometry_added = False # Flag para verificar se a geometria já foi adicionada ao visualizador
        self.vis.get_render_option().point_size = 0.1 # Tamanho do ponto na visualização

    # Função de callback chamada quando uma nova mensagem PointCloud2 é recebida
    def callback(self, msg):
        new_points = self.convert_pointcloud2_to_numpy(msg) # Chama função que converte a mensagem PointCloud2 para um array NumPy
        # Filtra os pontos com base nos limites definidos e mantém apenas os pontos dentro dos limites definidos
        new_points = new_points[(new_points[:, 0] >= self.x_min) & (new_points[:, 0] <= self.x_max) &
                                (new_points[:, 1] >= self.y_min) & (new_points[:, 1] <= self.y_max) &
                                (new_points[:, 2] >= self.z_min) & (new_points[:, 2] <= self.z_max)]
        self.accumulated_points.extend(new_points) # Adiciona os novos pontos filtrados na lista de pontos acumulados

        self.point_cloud.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points)) # Cria uma nuvem de pontos Open3D a partir dos pontos acumulados
        
        # Verifica se a geometria já foi adicionada ao visualizador se foi faz a atualização da geometria, se não foi adiciona a geometria
        if not self.geometry_added:
            self.vis.add_geometry(self.point_cloud) # Adiciona a nuvem de pontos ao visualizador
            self.geometry_added = True # Marca que a geometria foi adicionada
        else:
            self.vis.update_geometry(self.point_cloud) # Atualiza a geometria da nuvem de pontos no visualizador
        self.vis.poll_events()  # Processa eventos do visualizador
        self.vis.update_renderer() # Atualiza o renderizador do visualizador

    # Função para converter a mensagem PointCloud2 em um array NumPy
    def convert_pointcloud2_to_numpy(self, msg):
        point_step = msg.point_step # Tamanho de cada ponto na mensagem
        data = msg.data # Dados brutos da mensagem PointCloud2
        points = [] # Lista para armazenar os pontos convertidos
        for i in range(0, len(data), point_step):
            try:    # Tenta desempacotar os dados binários para obter as coordenadas x, y, z
                x, y, z = struct.unpack_from('fff', data, i)    # Desempacota os dados binários para obter as coordenadas x, y, z
                points.append([x, y, z])    # Adiciona as coordenadas x, y, z à lista de pontos
            except struct.error:    # Trata erros de desempacotamento, caso os dados não estejam completos
                continue        # Ignora pontos com dados incompletos e recomeça o loop
        return np.array(points) # Retorna os pontos como um array NumPy
    
    # Função para detectar e segmentar o objeto na nuvem de pontos acumulada
    def detect_and_segment_object(self):
       # ================ Funções auxiliares =========================
       # Função para criar uma OBB sólida e suas arestas
       def create_solid_obb(obb, color=(0, 0, 1)):
            mesh = o3d.geometry.TriangleMesh.create_from_oriented_bounding_box(obb) # Cria uma malha a partir da OBB
            #mesh.paint_uniform_color(color)
            mesh.compute_vertex_normals() # Calcula as normais dos vértices da malha
            
            # Arestas para contorno
            arestas = o3d.geometry.LineSet.create_from_oriented_bounding_box(obb)
            arestas.paint_uniform_color([1, 0, 0])  # Vermelho cor das arestas 
                    
            return mesh, arestas # Retorna a malha sólida e as arestas da OBB 
       
         # Função para verificar se o cluster estabilizou
       def cluster_crescimento_estabilizado(hist, delta_thresh=30, window=3):
            if len(hist) < window:
                return False  # precisa de mais amostras

            diffs = [abs(hist[-i] - hist[-i-1]) for i in range(1, window)]
            return all(d < delta_thresh for d in diffs)

         # Função para verificar se a bounding box estabilizou
       def bounding_box_estabilizou(pcd, bb_hist, delta_thresh=0.03, janela=3): # delta_thresh = entre 0.167 m e 0.17 m Janela entre 2 e 3
            """
            Verifica se a bounding box parou de crescer em X e Y.

            Parâmetros:
            - pcd: open3d.geometry.PointCloud - nuvem de pontos atual.
            - bb_hist: list - histórico de (width, length) da bounding box.
            - delta_thresh: float - tolerância de variação para considerar "estável" (em metros).
            - janela: int - número de medidas anteriores a considerar.

            Retorna:
            - bool: True se a bounding box estabilizou, False caso contrário.
            """

            # Calcula bounding box atual
            bbox = pcd.get_minimal_oriented_bounding_box()
            extent = bbox.extent  # [width_x, height_y, height_z]
            
            #width = extent[0]
            #length = extent[1]

            dim1, dim2 = extent[0], extent[1]
            length = max(dim1, dim2)
            width = min(dim1, dim2) 

            # Adiciona ao histórico
            bb_hist.append((width, length))

            # Garante tamanho máximo da janela
            if len(bb_hist) > janela:
                bb_hist.pop(0)

            # Se ainda não temos histórico suficiente, não estabilizou
            if len(bb_hist) < janela:
                return False

            # Verifica a variação nas últimas medições
            widths = [w for w, l in bb_hist]
            lengths = [l for w, l in bb_hist]

            max_w, min_w = max(widths), min(widths)
            max_l, min_l = max(lengths), min(lengths)

            # Se as variações estão dentro do limiar, consideramos estabilizado
            if (max_w - min_w) < delta_thresh and (max_l - min_l) < delta_thresh:
                return True

            return False
       
       # Função para calcular dimensões e volume do OBB
       def calcular_dimensoes_e_volume(obb):
            volume = 0
            comprimento = 0
            largura = 0
            altura = 0
            heightSensorGround = 1.55  # Altura do sensor em relação ao chão

            # --- Cálculo da altura do objeto ---
            z_values = np.asarray(pcd.points)[:, 2] # Obtém um vetor dos valores Z da nuvem de pontos
            objectTop = np.percentile(z_values, 5)  # Obtém o percentil 5 dos valores Z (ajustável)
            heightObject = heightSensorGround - objectTop - 0.10  # Calcula a altura do objeto em relação à plataforma no chão (10cm)
            heightObject = max(0.01, heightObject)  # Garante altura mínima

            # --- Identificação do eixo Z da OBB ---
            z_global = np.array([0, 0, 1])  # Vetor Z global apontando para baixo
            dot_products = np.abs(np.dot(obb.R.T, z_global)) # Calcula o produto escalar entre o vetor Z global e os vetores de rotação da OBB
            z_index = np.argmax(dot_products) # Encontra o índice do vetor de rotação mais próximo do Z global

            # --- Cálculo das dimensões ---
            xy_indices = [i for i in range(3) if i != z_index] # Índices dos eixos X e Y (excluindo Z)
            largura = min(obb.extent[xy_indices[0]], obb.extent[xy_indices[1]]) # Largura é o menor dos dois eixos X e Y
            comprimento = max(obb.extent[xy_indices[0]], obb.extent[xy_indices[1]]) # Comprimento é o maior dos dois eixos X e Y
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

            # --- Extrusão para baixo ---
            novo_extent = np.array([comprimento, largura, heightObject])
            novo_center = obb.center.copy()
            novo_center += obb.R[:, 2] * (heightObject / 2)  # Sinal "+" para extrudar para baixo

            obb_corrigida = o3d.geometry.OrientedBoundingBox(novo_center, obb.R, novo_extent)
            return obb_corrigida, volume, comprimento, largura, altura  # retorna OBB e dimensões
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
       # ===================  Fim das funções auxiliares =========================

       global testsOk, start_time, bb_hist, endReadSensor  # Indica que será usado a variável global
       volume = 0
       comprimento = 0
       largura = 0
       altura = 0
       
       # Iniciar detecção e segmentação do objeto
       print("Iniciando detecção do objeto completo com bounding box...")
       # Criar nuvem de pontos
       pcd = o3d.geometry.PointCloud()
       pcd.points = o3d.utility.Vector3dVector(np.array(self.accumulated_points))

       # Filtro: downsampling com voxel grid
       voxel_size = 0.015 # densidade da nuvem entre 0.005 a 0.02 (fora disso não ficou bom)
       pcd = pcd.voxel_down_sample(voxel_size=voxel_size)

       # Filtro: remoção de outliers
       pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=50, std_ratio=0.25) #std_ratio entre 0.1 e 0.25 (fora disso não ficou bom)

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
       """
       cluster_size_history.append(merged_points.shape[0]) # Adiciona o tamanho do cluster atual ao histórico

       # Verificar se o cluster estabilizou
       if cluster_crescimento_estabilizado(cluster_size_history):
            print("Cluster parou de crescer — critério de parada atingido.") 
        """

       # Criar ponto de nuvem e OBB
       object_pcd = o3d.geometry.PointCloud()
       object_pcd.points = o3d.utility.Vector3dVector(merged_points)

       if bounding_box_estabilizou(object_pcd, bb_hist):
            print("Bounding box estabilizada. Pode encerrar aquisição.")
            endReadSensor=True

       obb = object_pcd.get_minimal_oriented_bounding_box() # Caixa delimitadora mínima
       #obb = object_pcd.get_axis_aligned_bounding_box() # Caixa delimitadora alinhada ao eixo 0não funcionou bem)
       obb.color = (1, 0, 0)
       obb_axes = create_axis_lines(origin=obb.center, rotation=obb.R, size=0.2) # Eixos de referência caixa OBB original

       """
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
           )"""
         
       # Criar eixos de referência
       sensor_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2, origin=[0, 0, 0])

       # Calcular volume e Visualizar OBB sólida e arestas
       obb_corrigida, volume, comprimento, largura, altura = calcular_dimensoes_e_volume(obb)
       obb_solida, obb_arestas = create_solid_obb(obb_corrigida)

       # Finalizar tempo de execução
       end_time = time.time()
       elapsed_time = end_time - start_time
       print(f"Tempo total de execução: {elapsed_time:.2f} segundos")
       if endReadSensor: #elapsed_time > 1.5: 
        if ((volume >= (self.volumeStandard - 0.005)) and (volume <= (self.volumeStandard + 0.005))):
                print("Tentativa bem-sucedida! Volume dentro do padrão.") 
                testsOk += 1  # incrementa o contador

                # Criação do diretório (só precisa ser feito uma vez)
                output_dir = Path.home() / "PCDs/BoundingBoxVolume/OutrosTestes/Pacote_3_T1" # Define o diretório de saída
                output_dir.mkdir(parents=True, exist_ok=True)

                # Adiciona o número da tentativa nos nomes dos arquivos
                num = testsOk  # Número da tentativa bem-sucedida
                # Caminhos para salvar os arquivos
                pcd_path = output_dir / f"nuvem_acumulada_{num}.pcd"
                obb_path = output_dir / f"obb_{num}.ply"
                csv_path = output_dir / f"resultado_volume_{num}.csv"

                # Salvar nuvem de pontos e OBB
                o3d.io.write_point_cloud(str(pcd_path), pcd)
                print(f"Nuvem de pontos acumulada salva em '{pcd_path}'.")

                o3d.io.write_triangle_mesh(str(obb_path), obb_solida)
                print(f"OBB salva em '{obb_path}'.")

                # Dados a salvar
                dados = {
                    "Volume OBB (m³)": round(obb.volume(), 3),
                    "Comprimento (m)": round(comprimento, 3),
                    "Largura (m)": round(largura, 3),
                    "Altura (m)": round(altura, 3),
                    "Volume calculado (m³)": round(volume, 6),
                    "Tempo de execução": round(elapsed_time, 2)
                }

                # Salvar CSV individual para cada tentativa
                with open(csv_path, mode='w', newline='') as csvfile:
                    writer = csv.DictWriter(csvfile, fieldnames=dados.keys())
                    writer.writeheader()
                    writer.writerow(dados)

                print(f"Resultados salvos em: {csv_path}")

                # --- Visualização temporária ---
                o3d.visualization.draw_geometries(
                    [pcd, obb],
                        window_name="OBB com Extrusão Corrigida"
                    )

def main():
    global tests, testsOk, start_time, bb_hist, endReadSensor  # Indica que será usado as variáveis globais
    tmax = 1.5 # Tempo de aquisição: 0.25 melhor (mais preciso), 0.3 s (default) 90 s(capta a caixa toda)
    # Inicio das tentativas de coletas de dados do LiDAR
    print("Iniciando coleta de dados do LiDAR...")
    # Loop de coleta de dados
    while tests < 10:  # Tenta até encontrar 10 tentativas bem-sucedidas
        rclpy.init()
        node = LidarSubscriber()
        start_time = time.time()    # Reinicia o cronômetro para a próxima tentativa
        while ((time.time() - start_time) < tmax) and not endReadSensor:
            rclpy.spin_once(node, timeout_sec=0.1)
            # Após tempo de coleta, detectar e segmentar o objeto
            node.detect_and_segment_object()
        tests += 1
        print(f"Tentativa {tests} concluída.")
        endReadSensor=False
        node.destroy_node()
        rclpy.shutdown()
        time.sleep(1)  # Pausa de 1 segundo entre as tentativas
        # Verifica se foram feitas 3 tentativas bem-sucedidas        
        if testsOk == 3:
            print("Foram registradas 3 tentativas bem-sucedidas. Encerrando o programa.")
            break

if __name__ == '__main__':
    main()

