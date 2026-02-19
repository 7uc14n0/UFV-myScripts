import numpy as np

# Carregar os dados
poses = np.loadtxt("/home/luciano/maps/poses.csv", delimiter=",", skiprows=1)

# Remover valores NaN
poses_cleaned = poses[~np.isnan(poses).any(axis=1)]

# Definir um intervalo razoável para coordenadas (por exemplo, -1000 a 1000)
valid_range = (-1000, 1000)

# Filtrar apenas os pontos dentro desse intervalo para x, y, z
poses_filtered = poses_cleaned[
    (poses_cleaned[:, 0] > valid_range[0]) & (poses_cleaned[:, 0] < valid_range[1]) &
    (poses_cleaned[:, 1] > valid_range[0]) & (poses_cleaned[:, 1] < valid_range[1]) &
    (poses_cleaned[:, 2] > valid_range[0]) & (poses_cleaned[:, 2] < valid_range[1])
]

# Salvar os dados filtrados
np.savetxt("/home/luciano/maps/poses_filtered.csv", poses_filtered, delimiter=",")

print(f"Pontos restantes após o filtro: {poses_filtered.shape[0]}")
