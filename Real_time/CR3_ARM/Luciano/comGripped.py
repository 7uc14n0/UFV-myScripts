# Este programa em python liga ou desliga um eletroima no arduino nano via serial. 
# A comunicação é feita via serial utilizando a biblioteca pyserial.
# O ima está conectado no pino 13 do arduino nano.
# Para isso o programa deve solicitar o usuário digitar liga ou desliga o eletroima,
# e enviar o caracter de acordo com a informação do usuário via serial para o arduino.
# Sendo L para ligar e D para desligar o eletroima.

import serial
import time 
# Configura a porta serial e a taxa de transmissão
porta_serial = '/dev/ttyUSB0'  # Substitua pela porta correta do seu sistema
baud_rate = 115200  
# Taxa de transmissão (deve ser a mesma configurada no Arduino)
# Cria o objeto serial
arduino = serial.Serial(porta_serial, baud_rate)
time.sleep(2)  # Aguarda a conexão ser estabelecida
while True:
    comando = input("Digite 'Liga' para ligar o Eletroima ou 'Desliga' para desligar o Eletroima (ou 'sair' para encerrar): ").strip().lower()
    if comando == 'Liga':
        arduino.write(b'L')  # Envia o caracter 'L' para ligar o LED
        print("Eletroima ligado.")
    elif comando == 'Desliga':
        arduino.write(b'D')  # Envia o caracter 'D' para desligar o LED
        print("Eletroima desligado.")
    elif comando == 'Sair':
        print("Encerrando o programa.")
        break
    else:
        print("Comando inválido. Por favor, digite 'Liga', 'Desliga' ou 'Sair'.")