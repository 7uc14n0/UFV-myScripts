import open3d as o3d
import numpy as np

# Carregar poses do CSV (x, y, z) e tratar possíveis valores inválidos
poses = np.loadtxt("/home/luciano/maps/poses2.csv", delimiter=",", skiprows=1)

# Filtrar linhas com valores nan (não numéricos) ou infinitos
valid_poses = poses[np.isfinite(poses).all(axis=1)]  # Mantém apenas as linhas com valores finitos

# Verifique se o filtro deu certo
print("Primeiros pontos válidos:", valid_poses[:5])

# Apenas as coordenadas x, y, z
points = valid_poses[:, :3]  

# Verificar a escala dos dados (centrar os pontos na origem)
center = np.mean(points, axis=0)
points -= center  # Subtrai o centro de todos os pontos para centralizar

# Criar nuvem de pontos Open3D (para visualizar cada pose)
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points)

# Criar linhas conectando os pontos (trajetória)
lines = [[i, i + 1] for i in range(len(points) - 1)]
line_set = o3d.geometry.LineSet()
line_set.points = o3d.utility.Vector3dVector(points)
line_set.lines = o3d.utility.Vector2iVector(lines)

# Definir cores para os pontos e linhas (opcional)
pcd.paint_uniform_color([0, 0, 1])  # Cor azul para os pontos
line_set.paint_uniform_color([1, 0, 0])  # Cor vermelha para as linhas

# Adicionar uma referência visual (por exemplo, um cubo)
mesh = o3d.geometry.TriangleMesh.create_box(width=1, height=1, depth=1)
mesh.translate([-0.5, -0.5, -0.5])  # Posicionar o cubo na origem
mesh.paint_uniform_color([0.5, 0.5, 0.5])  # Cor cinza para o cubo

# Visualizar a trajetória do robô, incluindo a referência (cubo)
o3d.visualization.draw_geometries([pcd, line_set, mesh], window_name="Trajetória do Robô", width=800, height=600, point_show_normal=False)
