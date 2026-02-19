import open3d as o3d
import numpy as np

# Criar uma nuvem de pontos aleatória
points = np.random.rand(1000, 3)  # 1000 pontos em 3D
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points)

# Criar o visualizador e exibir
o3d.visualization.draw_geometries([pcd])
