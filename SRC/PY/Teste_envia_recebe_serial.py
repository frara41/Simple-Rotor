'''
Teste envia recebe Serial em 20261206 (rev. 5)
> Estabelece uma conexão serial com o Arduino do rotor, sem reiniciá-lo (DTR/RTS desligados)
> Na partida, pede a versão (V) e a posição (?)
> Envia comandos digitados no teclado, terminados em '\n'
> Uma thread em paralelo lê TUDO o que o Arduino envia, mas só imprime:
  - a resposta a cada comando (na hora);
  - as linhas VER e ERR (na hora);
  - as posições enviadas espontaneamente pelo Arduino, no máximo uma a cada INTERVALO
    segundos, sempre a mais recente (a última posição nunca se perde, só atrasa)
> "sair" (ou Ctrl+C) envia S ao Arduino, para o rotor, fecha a porta e encerra


Comandos:  az:el  |  N  SE  SD  (ou PNN PSE PSD)  |  S (parar)  |  R (limpar falha)  |  ?  |  V  |  sair
'''

import threading
import time
import serial

PORTA = 'COM5'            # no Linux: '/dev/ttyUSB0' ou '/dev/ttyACM0'
INTERVALO = 5.0           # s mínimos entre impressões de posições espontâneas
JANELA_RESPOSTA = 0.5     # s após um comando em que um POS é tratado como resposta

arduino = serial.Serial()
arduino.port = PORTA
arduino.baudrate = 9600
arduino.timeout = 0.2
arduino.dtr = False       # desligar DTR/RTS antes de abrir evita reiniciar o Arduino
arduino.rts = False
arduino.open()

ultimo_print = 0.0        # momento da última posição impressa
resposta_ate = 0.0        # até quando um POS recebido é a resposta ao último comando
rodando = True            # False = a thread de leitura termina (antes de fechar a porta)


def le_serial():
    global ultimo_print, resposta_ate
    buf = b''
    pendente = None       # posição mais recente ainda não impressa
    while rodando:
        buf += arduino.read(arduino.in_waiting or 1)   # espera até 0,2 s por 1 byte
        agora = time.time()

        while b'\n' in buf:
            linha, buf = buf.split(b'\n', 1)
            texto = linha.decode('ascii', 'ignore').strip()
            if texto.startswith('VER'):
                print('<< ' + texto)
                resposta_ate = 0.0                # VER já foi a resposta ao "V"
            elif texto.startswith('ERR'):
                print('<< ' + texto)
                resposta_ate = 0.0                # ERR pode ser a resposta a um alvo durante a falha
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

arduino.write(b'V\n')                          # versão gravada na placa
time.sleep(0.3)                                # o VER zera resposta_ate; por isso o "?" vai depois
resposta_ate = time.time() + JANELA_RESPOSTA
arduino.write(b'?\n')                          # posição atual

while True:
    try:
        msg = input().strip()
    except (KeyboardInterrupt, EOFError):      # Ctrl+C também encerra do mesmo jeito
        msg = 'sair'
    if msg.lower() == 'sair':
        resposta_ate = time.time() + JANELA_RESPOSTA
        arduino.write(b'S\n')                  # para o rotor antes de sair
        time.sleep(0.5)                        # deixa a resposta chegar
        break
    if msg:
        resposta_ate = time.time() + JANELA_RESPOSTA
        arduino.write((msg + '\n').encode('utf-8'))

rodando = False
time.sleep(0.3)        # a thread termina a leitura em andamento (timeout 0,2 s)
arduino.close()
print('porta fechada')
