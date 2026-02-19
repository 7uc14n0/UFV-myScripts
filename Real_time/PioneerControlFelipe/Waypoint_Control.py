import time
import numpy as np
import matplotlib.pyplot as plt 
from Pioneer3DX import Pioneer3DX

# ========================================== Inicializa a Classe ========================================
P = Pioneer3DX()

# ====================================== Atualiza a posição Inicial =====================================
# P.pPos.X[0] = -1
# P.pPos.X[1] = 1
# P.pPos.X[5] = np.deg2rad(45)

# ==================================== Abre e Incializa a Simulação =====================================
P.rConnect("R")
input("Pressione Enter para continuar...")

# ======================================== Inicializa as Variáveis ======================================
tmax = 40
t_start = time.time()
tc_start = time.time()

XX = []
# =========================================== Loop de Controle ==========================================
while time.time() - t_start < tmax:
    if time.time() - tc_start > P.pPar.Ts:
        tc_start = time.time()
        # ===================================== Atualiza as Posições ====================================
        P.rGetSensorData()

        # ===================================== Tarefas de Simulação ====================================
        if time.time() - t_start > 30:
            P.pPos.Xd[0] = 1.5
            P.pPos.Xd[1] = 1.5
        elif time.time() - t_start > 20:
            P.pPos.Xd[0] = -1.5
            P.pPos.Xd[1] = 1.5
        elif time.time() - t_start > 10:
            P.pPos.Xd[0] = -1.5
            P.pPos.Xd[1] = -1.5
        else:
            P.pPos.Xd[0] = 1.5
            P.pPos.Xd[1] = -1.5

        # ===================================== Sinais de Controle ======================================
        P.sController()
        P.rSendControlSignals()
        # ====================================== Atualiza os Dados ======================================
        new_row = np.concatenate((P.pPos.X[[0, 1, 5]].flatten(),
                                   P.pSC.Ud.flatten(), [time.time() - t_start]))
        XX.append(new_row)

# =========================================== Para a Simulação ==========================================
P.rDisconnect()

# ============================================ Salva os Dados ===========================================
np.savetxt('Data_test.txt', 
           np.vstack(XX), 
           fmt='%.4f', 
           delimiter='\t')

# ========================================= Plot das Variáveis ==========================================
# XX = np.loadtxt('Data_test.txt')
XX = np.array(XX)

# Primeira figura: Plots de sinais de controle (u, w)
plt.figure(1)
plt.subplot(311)
plt.plot(XX[:,5], XX[:,3], label='u', color="blue")
plt.plot(XX[:,5], XX[:,4], label='w', color="red")
plt.legend()
plt.grid(True)

plt.subplot(312)
plt.plot(XX[:,5], XX[:,3], color="blue")
plt.ylabel("u")
plt.grid(True)

plt.subplot(313)
plt.plot(XX[:,5], XX[:,4], color="red")
plt.ylabel("w")
plt.xlabel("tempo(s)")
plt.grid(True)

plt.tight_layout()

# Segunda figura: Plots de posição (x, y, psi)
plt.figure(2)
plt.subplot(311)
plt.plot(XX[:,5], XX[:,0], color="blue")
plt.ylabel("x")
plt.grid(True)

plt.subplot(312)
plt.plot(XX[:,5], XX[:,1], color="green")
plt.ylabel("y")
plt.grid(True)

plt.subplot(313)
plt.plot(XX[:,5], XX[:,2], color="red")
plt.ylabel("psi")
plt.xlabel("tempo(s)")
plt.grid(True)

plt.tight_layout()
plt.show()