from pathlib import Path
import open3d as o3d
import numpy as np
from sklearn.cluster import DBSCAN
from collections import defaultdict
import copy

# Função para calcular volume via Voxelization
def calcular_volume_hibrido(pcd, voxel_size=0.02, eps_z=0.03, eps_x=0.03, min_voxels=30):
            """
            Estima o volume de objetos irregulares combinando projeções XY (topos) e YZ (faces),
            e tirando a média dos volumes estimados para melhorar a precisão.

            Parâmetros:
            - pcd: open3d.geometry.PointCloud - nuvem de pontos segmentada.
            - voxel_size: float - tamanho dos voxels.
            - eps_z: float - agrupamento de topos no eixo Z.
            - eps_x: float - agrupamento de faces no eixo X.
            - min_voxels: int - mínimo de voxels por grupo.

            Retorna:
            - volume_total: float - volume estimado médio.
            - volume_topo: float - volume a partir dos topos (XY).
            - volume_face: float - volume a partir das faces (YZ).
            """

            voxel_grid = o3d.geometry.VoxelGrid.create_from_point_cloud(pcd, voxel_size=voxel_size)
            voxels = voxel_grid.get_voxels()
            if len(voxels) == 0:
                print("Nenhum voxel encontrado.")
                return 0.0, 0.0, 0.0

            voxel_centers_idx = np.array([v.grid_index for v in voxels])
            voxel_centers_real = voxel_centers_idx * voxel_size

            z_chao = np.max(voxel_centers_real[:, 2])  # maior Z (mais próximo do chão)
            x_fundo = np.max(voxel_centers_real[:, 0])  # maior X (profundidade)

            volume_topo = 0.0
            volume_face = 0.0

            # --- TOPO: projeção XY + altura relativa ---
            z_values = voxel_centers_real[:, 2].reshape(-1, 1)
            db_topo = DBSCAN(eps=eps_z, min_samples=min_voxels).fit(z_values)
            for label in set(db_topo.labels_):
                if label == -1:
                    continue
                cluster = voxel_centers_real[db_topo.labels_ == label]
                xy_cells = set((int(v[0]/voxel_size), int(v[1]/voxel_size)) for v in cluster)
                area_xy = len(xy_cells) * voxel_size**2
                z_medio = np.mean(cluster[:, 2])
                altura = z_chao - z_medio
                volume_topo += area_xy * altura
                #print("altura :", altura)

            # --- FACE: projeção YZ + profundidade relativa ---
            x_values = voxel_centers_real[:, 0].reshape(-1, 1)
            db_face = DBSCAN(eps=eps_x, min_samples=min_voxels).fit(x_values)
            for label in set(db_face.labels_):
                if label == -1:
                    continue
                cluster = voxel_centers_real[db_face.labels_ == label]
                yz_cells = set((int(v[1]/voxel_size), int(v[2]/voxel_size)) for v in cluster)
                area_yz = len(yz_cells) * voxel_size**2
                x_medio = np.min(cluster[:, 0])
                profundidade = x_fundo - x_medio
                volume_face += area_yz * profundidade

            # Volume médio entre as duas estimativas
            volume_total = (volume_topo + volume_face) / 2

            print(f"[TOPO] Volume estimado: {volume_topo:.6f} m³")
            print(f"[FACE] Volume estimado: {volume_face:.6f} m³")
            print(f"[MÉDIA] Volume final estimado: {volume_total:.6f} m³")

            return voxel_grid, volume_total

# Caminho seguro para o arquivo PCD usando Path.home()
pcd_path = Path.home() / "PCDs/BoundingBoxVolume/OutrosTestes/Pacote_1_T2/nuvem_acumulada_3.pcd"

# Carrega o PCD
pcd = o3d.io.read_point_cloud(str(pcd_path))  # converte para string
N= len(pcd.points)
pcd_shifted = copy.deepcopy(pcd)
pcd_shifted.colors = o3d.utility.Vector3dVector(np.random.uniform(0,1,size=(N,3)))
#voxel_grid, volume = calcular_volume_hibrido(pcd_shifted)
#sensor_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)

# Verifica se foi carregado corretamente
if not pcd.is_empty():
    # Exibe o número de pontos da nuvem de pontos
    num_pontos = len(pcd.points)
    print(f"Número de pontos da nuvem: {num_pontos}")

    # Ajusta a posição da nuvem de pontos para visualização
    shift = np.array([-1, 0, 0])  # ajuste conforme necessário
    pcd.translate(shift)

    o3d.visualization.draw_geometries(
        [pcd],
        window_name="VoxelGrid (esquerda) | Nuvem de Pontos (direita)"
    )
else:
    print(f"Erro: não foi possível carregar a nuvem de pontos em {pcd_path}")

