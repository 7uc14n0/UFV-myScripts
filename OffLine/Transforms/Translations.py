import numpy as np
import matplotlib.pyplot as plt

# --- Pontos originais (você pode adicionar mais depois)
points = np.array([
    [0, 0, 0],   # origem
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1]
])

# --- Vetor de translação (dx, dy, dz)
T = np.array([2, 1, 3])

# --- Aplica a translação
translated_points = points + T

# --- Visualização
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.scatter(points[:,0], points[:,1], points[:,2], c='b', label='Original')
ax.scatter(translated_points[:,0], translated_points[:,1], translated_points[:,2], c='r', label='Transladado')

for i in range(len(points)):
    ax.plot([points[i,0], translated_points[i,0]],
            [points[i,1], translated_points[i,1]],
            [points[i,2], translated_points[i,2]], 'k--', alpha=0.5)

ax.legend()
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('Translação 3D')
plt.show()
