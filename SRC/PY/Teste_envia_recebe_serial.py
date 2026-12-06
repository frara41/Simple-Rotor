'''
Teste envia recebe Serial em 20261123 (rev. 4)
> Estabelece uma conexão serial com o Arduino do rotor
> Envia comandos digitados no teclado, terminados em '\n'
> Uma thread em paralelo lê TUDO o que o Arduino envia, mas só imprime:
  - a resposta a cada comando (na hora);
  - a linha VER (na hora);
  - as posições enviadas espontaneamente pelo Arduino, no máximo uma a cada INTERVALO
    segundos, sempre a mais recente (a última posição nunca se perde, só atrasa)


Comandos:  az:el  |  PNN  PSE  PSD  |  ?  (posição)  |  V  (versão)  |  sair
'''

import threading
import time
import serial

PORTA = 'COM5'            # no Linux: '/dev/ttyUSB0' ou '/dev/ttyACM0'
INTERVALO = 5.0           # s mínimos entre impressões de posições espontâneas
JANELA_RESPOSTA = 0.5     # s após um comando em que um POS é tratado como resposta

arduino = serial.Serial(PORTA, 9600, timeout=0.2)

ultimo_print = 0.0        # momento da última posição impressa
resposta_ate = 0.0        # até quando um POS recebido é a resposta ao último comando


def le_serial():
    global ultimo_print, resposta_ate
    buf = b''
    pendente = None       # posição mais recente ainda não impressa
    while True:
        buf += arduino.read(arduino.in_waiting or 1)   # espera até 0,2 s por 1 byte
        agora = time.time()

        while b'\n' in buf:
            linha, buf = buf.split(b'\n', 1)
            texto = linha.decode('ascii', 'ignore').strip()
            if texto.startswith('VER'):
                print('<< ' + texto)
                resposta_ate = 0.0                # VER já foi a resposta ao "V"
            elif texto.startswith('POS'):
                if agora < resposta_ate:          # resposta ao comando: imprime já
                    print('<< ' + texto)
                    ultimo_print = agora
                    resposta_ate = 0.0
                    pendente = None
                else:                             # espontânea: só guarda a mais recente
                    pendente = texto

        # a cada volta (no máximo 0,2 s), imprime a pendente se já passou o INTERVALO
        if pendente and agora - ultimo_print >= INTERVALO:
            print('<< ' + pendente)
            ultimo_print = agora
            pendente = None


threading.Thread(target=le_serial, daemon=True).start()

time.sleep(2)   # se a placa reiniciou ao abrir a porta, espera o bootloader
print(__doc__.strip().splitlines()[-1])

while True:
    msg = input().strip()
    if msg.lower() == 'sair':
        break
    if msg:
        resposta_ate = time.time() + JANELA_RESPOSTA
        arduino.write((msg + '\n').encode('utf-8'))
