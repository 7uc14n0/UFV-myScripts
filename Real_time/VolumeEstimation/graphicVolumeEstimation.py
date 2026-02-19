import matplotlib.pyplot as plt
import numpy as np

# Dados
boxes = ['Box 1', 'Box 2', 'Box 3', 'Box 4']
manual_volume = np.array([1.000, 3.750, 6.000, 8.000])
estimated_volume = np.array([1.225, 3.645, 5.831, 8.480])

rmse = np.array([0.248, 0.400, 0.559, 0.902])
std_dev = np.array([0.124, 0.181, 0.257, 0.190])

x = np.arange(len(boxes))
width = 0.35

# Figura
fig, ax1 = plt.subplots(figsize=(7.5, 4.5))

# ----- Eixo Y esquerdo (RMSE e Std) -----
# tipos de cores: tab:blue, tab:orange, tab:green, tab:red, tab:purple, tab:brown, tab:pink, tab:gray, tab:olive, tab:cyan
ax1.plot(x, rmse, marker='o', linewidth=2,
         label='RMSE', color='tab:green')
ax1.plot(x, std_dev, marker='s', linestyle='--',
         linewidth=2, label='Standard Deviation', color='tab:blue')

ax1.set_ylabel('Error Metrics (L)')
ax1.grid(True, linestyle='--', alpha=0.6)

# ----- Eixo Y direito (Volumes) -----
ax2 = ax1.twinx()

ax2.bar(x - width/2, manual_volume, width,
        label='Manual Volume', edgecolor='black',
        color='tab:brown', alpha=0.8)
ax2.bar(x + width/2, estimated_volume, width,
        label='Estimated Volume', edgecolor='black',
        color='tab:gray', alpha=0.8)

ax2.set_ylabel('Volume (L)')

# ----- Eixo X -----
ax1.set_xticks(x)
ax1.set_xticklabels(boxes)
ax1.set_xlabel('Box')

# ----- Legenda combinada -----
lines_1, labels_1 = ax1.get_legend_handles_labels()
lines_2, labels_2 = ax2.get_legend_handles_labels()

ax1.legend(lines_1 + lines_2,
           labels_1 + labels_2,
           loc='upper left', fontsize=9)

plt.tight_layout()

# Salvar em alta qualidade
plt.savefig("volume_estimation_results.pdf", dpi=300, bbox_inches='tight')
plt.savefig("volume_estimation_results.eps", dpi=300, bbox_inches='tight')

plt.show()
