import RPi.GPIO as GPIO
import time

RELE_PIN = 17

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

def ligar_rele():
    print("Ligando...")
    # Configura como SAÍDA e manda 0V (GND)
    GPIO.setup(RELE_PIN, GPIO.OUT)
    GPIO.output(RELE_PIN, GPIO.LOW)

def desligar_rele():
    print("Desligando...")
    # TRUQUE: Configura como ENTRADA (Alta Impedância)
    # Isso corta o fio eletricamente, matando os 1.7V residuais
    GPIO.setup(RELE_PIN, GPIO.IN)

try:
    ligar_rele()
    time.sleep(2)
    
    desligar_rele()
    time.sleep(2)
    
    ligar_rele()
    time.sleep(2)
    
    desligar_rele()
    print("Teste finalizado com sucesso.")

except KeyboardInterrupt:
    pass
finally:
    GPIO.cleanup()