import numpy as np
import matplotlib.pyplot as plt

# --- Pontos originais
points = np.array([
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1]
])

# --- Ângulo de rotação (em graus → radianos)
theta = np.radians(45)  # 45 graus

# --- Matriz de rotação em torno do eixo Z
Rz = np.array([
    [np.cos(theta), -np.sin(theta), 0],
    [np.sin(theta),  np.cos(theta), 0],
    [0, 0, 1]
])

# --- Aplica a rotação
rotated_points = points @ Rz.T  # usa multiplicação matricial

# --- Visualização
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.scatter(points[:,0], points[:,1], points[:,2], c='b', label='Original')
ax.scatter(rotated_points[:,0], rotated_points[:,1], rotated_points[:,2], c='r', label='Rotacionado')

for i in range(len(points)):
    ax.plot([points[i,0], rotated_points[i,0]],
            [points[i,1], rotated_points[i,1]],
            [points[i,2], rotated_points[i,2]], 'k--', alpha=0.5)

ax.legend()
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('Rotação em torno do eixo Z')
plt.show()
