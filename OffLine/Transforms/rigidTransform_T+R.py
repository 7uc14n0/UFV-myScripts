import numpy as np
import matplotlib.pyplot as plt

# --- Pontos originais
points = np.array([
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 0]
])

# --- Ângulo de rotação (em radianos)
theta = np.radians(30)

# --- Matriz de rotação em torno de Z
Rz = np.array([
    [np.cos(theta), -np.sin(theta), 0],
    [np.sin(theta),  np.cos(theta), 0],
    [0, 0, 1]
])

# --- Vetor de translação
T = np.array([2, 1, 0.5])

# --- Aplica a transformação rígida
transformed_points = (points @ Rz.T) + T

# --- Visualização
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.scatter(points[:,0], points[:,1], points[:,2], c='b', label='Original')
ax.scatter(transformed_points[:,0], transformed_points[:,1], transformed_points[:,2], c='r', label='Transformado')

for i in range(len(points)):
    ax.plot([points[i,0], transformed_points[i,0]],
            [points[i,1], transformed_points[i,1]],
            [points[i,2], transformed_points[i,2]], 'k--', alpha=0.5)

ax.legend()
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('Rotação + Translação (Transformação Rígida)')
plt.show()
