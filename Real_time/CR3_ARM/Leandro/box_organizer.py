import rclpy
from rclpy.node import Node
import time

# Coordinates for each position (from your JSON)
pos_dict = {
    "medir": [451.7299, -322.4842, 291.4754, -177.3813, 2.8331, -110.7465],
    "pegar": [485.0523, -352.8466, -34.0246, -175.2268, 2.9311, -112.0326],
    "ajustar": [-21.2102, 472.8361, 359.418, -178.0278, 2.7354, 19.5741],
    "cx1": [262.4925, 476.4086, -216.0609, 179.6137, 3.2082, -13.9853],
    "cx2": [-20.956, 543.528, -216.0691, 179.6129, 3.2082, 17.0767],
    "cx3": [-256.1681, 480.0086, -215.9118, 179.6583, 3.2082, 42.9548],
    "cx4": [-433.5787, 328.6917, -215.914, 179.6581, 3.2082, 67.7018],
}


from dobot_msgs_v3.srv import MovJ

class BoxOrganizer(Node):
    def __init__(self):
        super().__init__('box_organizer')
        self.client_move = self.create_client(MovJ, '/dobot_bringup_v3/srv/MovJ')
        while not self.client_move.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Serviço MovJ não disponível, esperando...')

    def move_cr3(self, pose):
        movj = MovJ.Request()
        movj.x = pose[0]
        movj.y = pose[1]
        movj.z = pose[2]
        movj.rx = pose[3]
        movj.ry = pose[4]
        movj.rz = pose[5]
        self.get_logger().info(f'Movendo para: {pose}')
        self.client_move.call_async(movj)
        time.sleep(2)  # Aguarda o movimento ser iniciado

    def organize_box(self):
        volumes = []
        pos_map = {1: "cx1", 2: "cx2", 3: "cx3", 4: "cx4"}
        caixas = []  # lista de tuplas (volume, nome)
        for i in range(4):
            self.move_cr3(pos_dict["medir"])
            vol = None
            while vol is None:
                try:
                    vol = float(input(f"Digite o volume da caixa {i+1}: "))
                except ValueError:
                    continue
            caixas.append((vol, f"caixa{i+1}"))
            volumes.append(vol)

            # Ordena as caixas por volume
            caixas_ordenadas = sorted(caixas, key=lambda x: x[0])
            idx_novo = [v[0] for v in caixas_ordenadas].index(vol)

            # Só realoca se a nova caixa não for a maior
            if idx_novo < len(caixas_ordenadas) - 1:
                # Realoca todas as caixas após a nova posição para o próximo espaço disponível
                for shift_idx in range(len(caixas_ordenadas)-1, idx_novo, -1):
                    v, nome = caixas_ordenadas[shift_idx]
                    destino_antigo = pos_map[shift_idx+1]
                    destino_novo = pos_map[shift_idx+2] if (shift_idx+2)<=4 else pos_map[4]
                    self.move_cr3(pos_dict["ajustar"])
                    self.move_cr3(pos_dict[destino_antigo])
                    self.move_cr3(pos_dict["ajustar"])
                    self.move_cr3(pos_dict[destino_novo])
                    print(f"{nome} realocada para {destino_novo}")

            # Fluxo para inserir nova caixa: medir -> pegar -> ajustar -> cx
            self.move_cr3(pos_dict["medir"])
            self.move_cr3(pos_dict["pegar"])
            self.move_cr3(pos_dict["ajustar"])
            destino_novo = pos_map[idx_novo+1]
            self.move_cr3(pos_dict[destino_novo])
            print(f"Caixa de volume {vol} organizada em {destino_novo}!")
            self.move_cr3(pos_dict["medir"])

        print("Organização final concluída.")

def main(args=None):
    rclpy.init(args=args)
    node = BoxOrganizer()
    node.organize_box()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
