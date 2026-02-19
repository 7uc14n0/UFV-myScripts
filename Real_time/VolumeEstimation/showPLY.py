from pathlib import Path
import open3d as o3d

# Caminho seguro para o arquivo PLY usando Path.home()
ply_path = Path.home() / "PCDs/BoundingBoxVolume/obb_1.ply"

# Carrega a malha
mesh = o3d.io.read_triangle_mesh(str(ply_path))

# Verifica se foi carregado corretamente
if mesh.is_empty():
    print(f"Erro: não foi possível carregar a malha em {ply_path}")
else:
    mesh.compute_vertex_normals()
    o3d.visualization.draw_geometries([mesh], window_name="Visualização OBB (PLY)")
