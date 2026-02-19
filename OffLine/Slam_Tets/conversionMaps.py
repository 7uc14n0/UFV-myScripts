import os
import struct
import csv

def read_posegraph(file_path, output_csv):
    with open(file_path, "rb") as f:
        data = f.read()

    poses = []
    index = 0
    pose_size = 24 + 32  # 24 bytes para a posição (x, y, z) e 32 bytes para a orientação (qx, qy, qz, qw)

    while index + pose_size <= len(data):
        try:
            # Lê a posição (x, y, z) como doubles
            x, y, z = struct.unpack_from("ddd", data, index)
            index += 24  # Avança 3 * 8 bytes (double)

            # Lê a orientação (qx, qy, qz, qw) como doubles
            qx, qy, qz, qw = struct.unpack_from("dddd", data, index)
            index += 32  # Avança 4 * 8 bytes (double)

            # Verifica se os valores são válidos
            if not all([isinstance(val, float) for val in [x, y, z, qx, qy, qz, qw]]):
                print(f"Valores inválidos encontrados na pose: {x}, {y}, {z}, {qx}, {qy}, {qz}, {qw}")
                continue

            # Adiciona a pose na lista
            poses.append([x, y, z, qx, qy, qz, qw])

        except struct.error as e:
            print(f"Erro ao ler os dados no índice {index}: {e}")
            break  # Evita erro de leitura se os dados não estão completos ou bem formados

    # Salvar as poses no arquivo CSV
    with open(output_csv, "w", newline="") as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow(["x", "y", "z", "qx", "qy", "qz", "qw"])  # Cabeçalho
        writer.writerows(poses)

    print(f"Poses salvas com sucesso em: {output_csv}")

# Caminho do seu arquivo .posegraph
posegraph_path = "/home/luciano/maps/posegraph_mapCloud.posegraph"
output_csv_path = "/home/luciano/maps/poses2.csv"

# Executar a conversão
read_posegraph(posegraph_path, output_csv_path)