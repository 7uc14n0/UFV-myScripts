import time
import open3d as o3d
import numpy as np

vis = o3d.visualization.Visualizer()
vis.create_window("Test Open3D")
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(np.random.rand(1000, 3))
vis.add_geometry(pcd)

#for _ in range(100):  # Atualiza 100 vezes
    #vis.poll_events()
    #vis.update_renderer()
    #time.sleep(3)  # Pequeno atraso para evitar renderização excessiva

vis.run()
vis.destroy_window()
