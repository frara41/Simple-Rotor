''''
GPreader v20261206 (base: GPreader3c3 de 20250114)

===
Conecta com o Gpredict via TCP/IP
Implementa um subconjunto do protocolo Hamlib (rotctld) para controle de rotor
Recebe do Gpredict as coordenadas de apontamento do rotor
Verifica o delta entre o azimute recebido e o anterior. Só envia pela serial se o delta for maior que Dang
Envia as coordenadas pela serial para o controlador do rotor (Arduino)
Lê a posição informada pelo Arduino e a devolve ao Gpredict

===
Mudanças em 20261130:
 1. Serial: abertura sem reset da placa (DTR desligado), espera do boot, envio com '\n'
    (compatível com o firmware 4P2b e com o 4P2d)
 2. Protocolo com o Gpredict: aceita comandos com ou sem '\n' (o Gpredict 2.2.1 no Windows não
    envia o '\n'), separa comandos que cheguem juntos, exatamente uma resposta por comando, 'q' encerra sem erro, comandos desconhecidos recebem RPRT -4; código morto removido
 3. O comando 'p' devolve a posição lida do Arduino (linhas "POS az el" do firmware 4P2d).
    Elevação: fixa em EL_FIXA enquanto não houver pot de elevação (EL_FIXA = None usa o valor do Arduino)

Mudanças em 20261206 (firmware PT2ATC-RTR V0.3):
 I2. O comando 'S' (parar) do Gpredict é repassado ao Arduino ("S"), que para o rotor.
     O próximo alvo enviado pelo Gpredict libera o rotor de novo.
 I3. As linhas "ERR codigo" do Arduino são mostradas sempre no console (mesmo com DEBUG
     desligado), com o significado do código. O R (limpar falha) NÃO é enviado
     automaticamente: limpar a falha é decisão do operador.

Esta versão envia azimutes positivos e elevação; exige o Gpredict configurado para azimute 0 > 360 graus.

Pendências (próximas etapas):
 - aceitar números com ponto decimal e negativos no comando P
 - aceitar novas conexões sem encerrar o programa; reiniciar o estado a cada passagem
 - enviar sem o atraso de um ciclo; considerar a variação de elevação; não enviar "0:el" no início
 - substituir a tabela de quadrantes por desenrolamento contínuo do azimute
 - organizar em funções/configuração, mensagens de depuração com chave DEBUG

===
Para iniciar o rastreio:
 01 > conectar a interface do rotor na porta serial (PORTA_SERIAL, abaixo)
 02 > apontar o rotor para o norte geográfico (0) >> calibração de direção (comando PNN, se necessário)
 03 > rodar este código
 04 > no Gpredict, antenna control, selecionar o satélite alvo e iniciar o track
 05 > no Gpredict, antenna control, selecionar o device (Teste2) e engajar
'''
import re
import socket
import time
import serial


# =============================================================================================================
# Configuração

HOST = "localhost"         # (127.0.0.1)
PORT = 4533                # porta definida no Gpredict
PORTA_SERIAL = 'COM5'      # no Linux: '/dev/ttyUSB0' ou '/dev/ttyACM0'
BAUD = 9600
EL_FIXA = 30         # elevação informada ao Gpredict; None = usar a elevação informada pelo Arduino
DEBUG = True               # True = mostra todo o tráfego com o Gpredict (GP>, <GP) e com o Arduino (ARD>)
FALHAS = {'1': 'leitura do pot fora da faixa (fio do pot aberto ou em curto)'}   # códigos do "ERR"


# =============================================================================================================
# Variáveis de estado do rastreio (lógica original, sem alteração nesta versão)

azx = 0     # guarda valor anterior do azimute enviado pelo Gpredict
azini = 0   # guarda valor de azimute inicial medido, para avaliação do sentido de rotação
Dflag = 1   # indica se o sentido de rotação já foi obtido
flag = 1    # indica se o azimute inicial (azini) já foi definido
azflag = 1  # 1 = enviar azimute (houve mudança maior que Dang graus); 0 = não envia
Dang = 2    # delta em graus para que um novo azimute seja enviado para a serial (resolução de atualização do rotor)
sent = 0    # sentido de rotação: 1 se a passagem é em sentido horário, -1 se anti-horário
azmod = 0   # azimute modificado para o formato -270 >> 0 >> 270


# =============================================================================================================
# Comunicação serial com o Arduino

pos_rotor = None   # última posição recebida do Arduino: (az 0..359, el); None até o primeiro "POS"
rx_serial = b''    # bytes recebidos que ainda não formam uma linha completa


def abre_serial():
    '''Abre a porta serial tentando não reiniciar o Arduino (DTR/RTS desligados antes de abrir).'''
    ser = serial.Serial()
    ser.port = PORTA_SERIAL
    ser.baudrate = BAUD
    ser.timeout = 0        # leituras não bloqueantes
    ser.dtr = False        # no Windows costuma evitar o auto-reset; no Linux, ver "stty -hupcl"
    ser.rts = False
    ser.open()
    return ser


def le_serial():
    '''Consome tudo o que chegou do Arduino e atualiza pos_rotor com a última linha "POS az el".
    Linhas "VER ..." e "ERR ..." são impressas; as demais são ignoradas.'''
    global rx_serial, pos_rotor
    rx_serial += arduino.read(arduino.in_waiting)
    *linhas, rx_serial = rx_serial.split(b'\n')     # o pedaço final (incompleto) fica no buffer
    for linha in linhas:
        partes = linha.decode('ascii', 'ignore').split()
        if DEBUG:
            print('ARD> %s' % ' '.join(partes))
        if not partes:
            continue
        if partes[0] == 'VER':
            print('Arduino: %s' % ' '.join(partes))
        elif partes[0] == 'ERR':
            codigo = partes[1] if len(partes) > 1 else '?'
            print('*** FALHA NO ARDUINO: ERR %s - %s' % (codigo, FALHAS.get(codigo, 'código desconhecido')))
            print('*** o rotor não se move até a falha ser limpa '
                  '(corrija a causa e envie R, ou reinicie o Arduino)')
        elif partes[0] == 'POS' and len(partes) == 3:
            try:
                pos_rotor = (int(partes[1]) % 360, int(partes[2]))   # -270..270 -> 0..359
            except ValueError:
                pass


def envia_alvo(az, el):
    '''Envia o alvo ao Arduino no formato "az:el\\n".'''
    Adtin = "%s:%s" % (az, el)
    print('envio serial: %s ' % (Adtin))
    arduino.write((Adtin + '\n').encode('utf-8'))


# =============================================================================================================
# Tratamento dos comandos do Gpredict (cada função devolve a resposta a ser enviada)

def comando_p():
    '''"p": devolve a posição atual do rotor ao Gpredict.'''
    le_serial()
    if pos_rotor is None:
        az, el = 0, 0            # sem informação do Arduino (ex.: firmware 4P2b)
    else:
        az, el = pos_rotor
    if EL_FIXA is not None:
        el = EL_FIXA
    return b'%.6f\n%.6f\n' % (az, el)


def comando_P(cmd):
    '''"P az el": recebe o apontamento do satélite, converte o azimute e envia ao Arduino.'''
    global azx, azini, Dflag, flag, azflag, sent, azmod

    # Extrai as coordenadas (notação decimal do sistema com ",")
    match = re.match(r"^P\s+([\d,]+)\s+([\d,]+)$", cmd.decode('utf-8', 'ignore'))
    # match = re.match(r'^P\s+([\d.]+)\s+([\d.]+)$', Ordrs)  # versão para notação decimal com "."
    if not match:
        print('comando P não reconhecido: %s' % cmd)
        return b'RPRT -8\n'
    try:
        az = int(match.groups()[0][:-3])
        el = int(match.groups()[1][:-3])
    except ValueError:
        print('comando P não reconhecido: %s' % cmd)
        return b'RPRT -8\n'

    print('recebido GP: az = %s el = %s ' % (az, el))
    # Série de impressões para acompanhar o processamento da aplicação
    print('Dflag  = %s  ' % (Dflag))
    print('flag  = %s  ' % (flag))
    print('sent = %s  ' % (sent))
    print('azflag  = %s  ' % (azflag))
    deltaAZ = abs(az - azx)
    print('deltaAZ  = %s  ' % (deltaAZ))
    if (Dflag == 1):  # avalia direção de variação do rotor
        if (flag == 1):
            azini = az
            flag = 0
        if (abs(az - azini) > 1):
            sent = int((az - azini)/(abs(az - azini)))  # 1 = sentido horário, -1 = anti-horário
            Dflag = 0

    # Conversão do azimute do formato 0 >> 360 para o formato -270 >> 0 >> 270,
    # conforme o sentido da passagem e o quadrante de AOS do satélite
    if (sent == 1):  # se o movimento for horário:
        if (0 <= azini <= 90):
            azmod = az
        if (90 < azini <= 180):
            azmod = az - 360
        if (180 < azini <= 270):
            if (180 < az < 360):
                azmod = az - 360
            if (0 <= az <= 180):
                azmod = az
        if (270 < azini <= 360):
            if (180 < az < 360):
                azmod = az - 360
            if (0 <= az <= 180):
                azmod = az

    if (sent == -1):  # se o movimento for anti-horário:
        if (0 <= azini <= 90):
            if (180 < az < 360):
                azmod = az - 360
            if (0 <= az <= 180):
                azmod = az
        if (90 < azini <= 180):
            if (180 < az < 360):
                azmod = az - 360
            if (0 <= az <= 180):
                azmod = az
        if (180 < azini <= 270):
            azmod = az
        if (270 < azini <= 360):
            azmod = az - 360

    # Envio do alvo pela serial
    if (azflag == 1):  # confere se houve mudança significativa de azimute (maior que Dang graus)
        envia_alvo(azmod, el)

    if (deltaAZ < Dang):
        azflag = 0  # não envia azimute na próxima vez

    if (deltaAZ >= Dang):
        if (azx != 0):
            azflag = 1  # envia azimute na próxima vez, na condição "abs(az-azx) >= Dang graus"
        else:
            azflag = 0
        azx = az  # grava novo valor de azimute

    return b'RPRT 0\n'


def responde(conn, resposta):
    '''Envia a resposta ao Gpredict (e a mostra, se DEBUG).'''
    if DEBUG:
        print('<GP  %r' % resposta)
    conn.send(resposta)


def linhas_tcp(conn):
    '''Gerador: entrega um comando por vez; termina quando o Gpredict desconecta.
    O Gpredict 2.2.1 no Windows envia os comandos SEM o '\n' final (nas outras versões e
    sistemas, com '\n'). Como ele sempre espera a resposta antes de mandar o próximo comando,
    cada pacote recebido é tratado como completo: separado nos '\n' que houver, e o trecho
    final sem '\n' também é um comando.'''
    while True:
        dados = conn.recv(1024)
        if not dados:          # conexão encerrada pelo Gpredict
            return
        for linha in dados.split(b'\n'):
            linha = linha.strip()
            if linha:
                if DEBUG:
                    print('GP>  %r' % linha)
                yield linha


# =============================================================================================================
# Programa principal

try:                       # lista as portas seriais, para conferir qual é a do Arduino
    from serial.tools import list_ports
    print('portas seriais disponíveis:')
    for porta in list_ports.comports():
        print('   %s  -  %s' % (porta.device, porta.description))
except ImportError:
    pass

arduino = abre_serial()
print('porta %s aberta; aguardando o Arduino...' % PORTA_SERIAL)
time.sleep(2)              # se a placa reiniciou ao abrir a porta, espera o bootloader
arduino.write(b'V\n?\n')   # pede versão e posição (necessário quando a placa NÃO reinicia)
fim_espera = time.time() + 1.5
while pos_rotor is None and time.time() < fim_espera:
    le_serial()
    time.sleep(0.05)
if pos_rotor is None:
    print('ATENÇÃO: o Arduino não respondeu. Confira PORTA_SERIAL e o firmware (PT2ATC-RTR).')
else:
    print('posição inicial do rotor: az = %s el = %s' % pos_rotor)

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.bind((HOST, PORT))
    s.listen()
    print("servidor esperando")
    conn, addr = s.accept()
    with conn:
        print(f"Connected by {addr}   client")

        for cmd in linhas_tcp(conn):
            if cmd == b'p':
                responde(conn, comando_p())
            elif cmd.startswith(b'P'):
                responde(conn, comando_P(cmd))
            elif cmd == b'S':
                print('parada pedida pelo Gpredict: enviando S ao Arduino')
                arduino.write(b'S\n')
                responde(conn, b'RPRT 0\n')
            elif cmd == b'\\dump_state':
                responde(conn, b'RPRT 0\n')
            elif cmd == b'q':
                print('Gpredict encerrou a conexão (q)')
                break
            else:
                print('comando não implementado: %s' % cmd)
                responde(conn, b'RPRT -4\n')

arduino.close()
print('fim')
