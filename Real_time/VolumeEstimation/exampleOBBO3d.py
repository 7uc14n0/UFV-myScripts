import open3d as o3d
import numpy as np

# Criar uma nuvem de pontos aleatória (substitua por sua nuvem real)
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(np.random.rand(1000, 3))

# Calcular Axis-Aligned Bounding Box (AABB)
aabb = pcd.get_axis_aligned_bounding_box()
aabb.color = (0, 1, 0)  # Verde

# Calcular Oriented Bounding Box (OBB)
obb = pcd.get_oriented_bounding_box()
#obb = pcd.get_minimal_oriented_bounding_box() caixa delimitadora mínima
obb.color = (1, 0, 0)  # Vermelho

# Mostrar atributos principais
print("📦 AABB")
print("Centro:", aabb.get_center())
print("Dimensões (extent):", aabb.get_extent())
print("Volume estimado:", np.prod(aabb.get_extent()))
print()

print("📦 OBB")
print("Centro:", obb.center)
print("Dimensões (extent):", obb.extent)
print("Volume estimado:", obb.volume())

# Visualizar nuvem e caixas
o3d.visualization.draw_geometries([pcd, aabb, obb])
