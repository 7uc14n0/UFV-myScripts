import numpy as np
import matplotlib.pyplot as plt

# --- Função de rotação em torno do eixo Z ---
def rotacao_z(pontos, angulo_graus):
    angulo_rad = np.radians(angulo_graus)
    Rz = np.array([
        [np.cos(angulo_rad), -np.sin(angulo_rad), 0],
        [np.sin(angulo_rad),  np.cos(angulo_rad), 0],
        [0, 0, 1]
    ])
    return pontos @ Rz.T, Rz

# --- Triângulo inicial (pode alterar os pontos) ---
triangulo = np.array([
    [0, 0, 0],
    [1, 0, 0],
    [0.5, 0.7, 0]
])

# --- Aplicar rotação ---
angulo = 45  # graus
triangulo_rot, Rz = rotacao_z(triangulo, angulo)

# --- Visualização ---
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

# Triângulo original (azul)
ax.plot_trisurf(triangulo[:,0], triangulo[:,1], triangulo[:,2],
                color='blue', alpha=0.6, label='Original')

# Triângulo rotacionado (vermelho)
ax.plot_trisurf(triangulo_rot[:,0], triangulo_rot[:,1], triangulo_rot[:,2],
                color='red', alpha=0.6, label='Rotacionado')

# Setas (vetores de orientação)
ax.quiver(0, 0, 0, 1, 0, 0, color='blue', length=1, normalize=True)
ax.quiver(0, 0, 0, Rz[0,0], Rz[1,0], Rz[2,0], color='red', length=1, normalize=True)

# --- Configurações do gráfico ---
ax.set_title(f"Rotação de {angulo}° em torno do eixo Z")
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.view_init(elev=30, azim=45)
ax.set_box_aspect([1,1,0.5])

plt.show()
