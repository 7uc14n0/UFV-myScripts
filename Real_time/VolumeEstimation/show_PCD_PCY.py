import open3d as o3d
from pathlib import Path

# Caminhos para os arquivos
pcd_path = Path.home() / "PCDs/BoundingBoxVolume/Pacote_1/nuvem_acumulada_3.pcd"
ply_path = Path.home() / "PCDs/BoundingBoxVolume/Pacote_1/obb_1.ply"

# Carrega a nuvem de pontos
pcd = o3d.io.read_point_cloud(str(pcd_path))

obb = pcd.get_minimal_oriented_bounding_box() # Obtém a OBB da nuvem de pontos
obb.color = (0, 1, 0)  # Define a cor verde para a OBB

# Carrega a malha da OBB
obb_mesh = o3d.io.read_triangle_mesh(str(ply_path))
obb_mesh.compute_vertex_normals()  # Garante visibilidade correta

# Converter a malha da OBB em um LineSet (exibe apenas arestas)
obb_lines = o3d.geometry.LineSet.create_from_triangle_mesh(obb_mesh)
obb_lines.paint_uniform_color([1, 0, 0])  # Cor vermelha para as linhas

# Visualiza nuvem de pontos + linhas da OBB
o3d.visualization.draw_geometries(
    [pcd, obb_mesh, obb_lines],
    window_name="PCD + OBB (Arestas)",
    width=800,
    height=600
)
