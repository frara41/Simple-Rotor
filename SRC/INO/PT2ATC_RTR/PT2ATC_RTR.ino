
/* PT2ATC-RTR firmware V 0.0 - apontamento de rotor via serial, com feedback de posição por pot,
   visor OLED e velocidade calculada por PID.

   Calibrado para o Protótipo 02 (PVC). Esta versão controla apenas o AZIMUTE.

   Reinicio do desenvolvimento, com ajuda do Claudinho <> 20261206
   Mudanças em relação à 4P2b (versão em uso no rotor em nov/2026):
   - leitura serial não bloqueante (Serial.readString() travava o loop por 1 s a cada comando);
   - aceita mensagens terminadas em '\n' OU encerradas por silêncio (compatível com o GPreader atual);
   - validação de comandos (lixo na serial não leva mais o rotor para 0);
   - limites de curso efetivos (na 4P2b o ";" anulava os testes e o movimento não checava limites);
     AZmin/AZmax = -270/+270 equivalem a Potmin/Potmax = 282/742; comando do motor decidido em um só ponto;
   - PID com Input/Setpoint corretos e integrador zerado com o motor parado;
   - média de 8 leituras do pot e cálculo do ângulo em ponto flutuante com arredondamento;
   - OLED atualizado a cada T_OLED ms (antes travava o loop a cada volta);
   - sem objetos String (economia de RAM no Uno/Nano);
   - retorno de posição pela serial: linha "POS <az> <el>" (ver protocolo abaixo);
   - opção de manter a posição atual ao reiniciar, em vez de ir para o Norte.

   Protocolo serial (9600 bps):
   PC -> Arduino (terminar com '\n'; sem terminador também funciona, encerrado por silêncio de T_GAP ms)
     "az:el"   alvo, az em graus no formato do rotor (-270..270), el em graus
     "N"  ou "PNN"   parking Norte (0:0)
     "SE" ou "PSE"   parking Sul pela esquerda (-180:0)
     "SD" ou "PSD"   parking Sul pela direita (180:0)
     "S"       parar: o alvo passa a ser a posição atual e o motor fica desligado
               até chegar um novo alvo; responde com POS
     "R"  ou "RST"   limpar falha; responde com POS. Depois de limpar, o rotor fica parado
               até chegar um novo alvo. Se a causa continuar, a falha volta na hora.
     "?"       pede a posição atual
     "V"       pede a versão do código
   Os comandos são aceitos em maiúsculas ou minúsculas e reconhecidos pela linha inteira
   (S, SE e SD não se confundem). No Monitor Serial, use a opção "Nova linha".
   Arduino -> PC: "VER <nome e versão>\r\n" ao iniciar e em resposta a "V"
   Arduino -> PC: "POS <az> <el>\r\n"  (az no formato do rotor, -270..270), enviada:
     - ao iniciar (serve como sinal de "pronto");
     - em resposta a "?";
     - ao aceitar um novo alvo (confirma o recebimento);
     - quando o motor para: alvo alcançado ou ultrapassado, limite de curso, comando S ou falha;
     - a cada T_REPORT ms enquanto o motor estiver girando (T_REPORT = 0 desliga).
   Arduino -> PC: "ERR <codigo>\r\n" ao entrar em falha e em resposta a alvos recebidos
     durante a falha (em falha só ?, V, S e R/RST funcionam). Códigos:
     1 = leitura do pot fora da faixa possível (fio do pot aberto ou em curto).
     Os outros códigos ficam reservados.
   Nesta versão não há pot de elevação: <el> repete o alvo de elevação recebido.

   Visor OLED (F4, simplificado no F4.1 para economizar RAM):
   - abertura (T_SPLASH ms, sem travar o controle): PT2ATC-RTR, versão curta e 9600 bps;
   - linha de cima: estado à esquerda; "PC" e um círculo à direita (cheio se chegou um
     comando válido nos últimos T_PC ms);
   - "AZ" e a posição do rotor em fonte grande (-270..270); abaixo, a linha do alvo
     (seta para a direita/esquerda se o azimute vai aumentar/diminuir, "=" se parado).
   Estados: PARADO, PWM nnn (girando; nnn = PWM aplicado ao motor, 0..255), NO ALVO, PARK,
   PARADA (depois do S). O "PWM nnn" substituiu o "GIRANDO" para diagnóstico (D1).
   Alertas (linha de cima invertida), por prioridade:
     E1 POT  falha 1 (o mesmo código do "ERR 1" da serial), até o R; E2, E3... reservados
     A1 nnn  aviso 1: alvo de azimute fora da faixa (nnn = valor recusado; a linha do
             alvo mostra "x" e o valor), T_ALERTA ms ou até chegar um alvo válido
     A2 CMD  aviso 2: comando inválido ou elevação fora da faixa (idem)

   No Arduino Uno/Nano: A4 = SDA, A5 = SCL; o display funcionou com 3,3 V.
*/

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <PID_v1.h>
#include <math.h>

#define VERSAO_CURTA "V0.7"                                // atualize a cada alteração do código
#define VERSAO "PT2ATC-RTR  " VERSAO_CURTA " 20261209"     // linha VER (nome, versão e data)

// ---------------- Pinos ----------------
const int IN1 = 10;  // Pino IN1 da ponte H
const int IN2 = 11;  // Pino IN2 da ponte H
const int ENA = 9;   // Pino ENA da ponte H (PWM)
const int pin2 = A1; // pot de posição de azimute (pot2)

// ---------------- Calibração (RotorPotCall) ----------------
const long Pot180n = 359; // leitura do pot2 equivalente a -180 graus >> rotor2
const long Pot180p = 665; // leitura do pot2 equivalente a +180 graus >> rotor2

const long AZmin = -270; // curso mínimo do rotor, em graus
const long AZmax = 270;  // curso máximo do rotor, em graus
const long ELmin = -10;  // faixa aceita para o alvo de elevação
const long ELmax = 180;

// ---------------- Ajustes de operação ----------------
const int vmin = 120;                 // velocidade (PWM) mínima
const int tolPartida = 3;             // erro mínimo (graus) para o motor partir quando parado
const long AZ_FOLGA_FALHA = 20;       // leitura além de AZmin/AZmax + esta folga = falha do pot
const long AZcorteMin = -270;         // onde o motor é cortado (ajustar para dentro se o
const long AZcorteMax = 270;          //   rotor passar do ponto por inércia)
const unsigned long T_OLED = 250;     // ms entre atualizações do OLED
const unsigned long T_SPLASH = 2000;  // ms de exibição da tela de abertura
const unsigned long T_PC = 30000;     // ms sem comandos para apagar o indicador PC
const unsigned long T_ALERTA = 5000;  // ms de exibição dos avisos A1 e A2
const unsigned long T_REPORT = 1000;  // ms entre envios de posição com o motor girando (0 = desliga)
const unsigned long T_GAP = 30;       // ms de silêncio que encerram uma mensagem sem '\n'
const bool IR_PARA_NORTE_NO_BOOT = false; // true = comportamento antigo (vai para 0 ao reiniciar)

// ---------------- Estado ----------------
long Azr = 0;   // azimute do rotor (-270..270)
long Elr = 0;   // elevação do rotor (provisório: repete o alvo)
long AZgp = 0;  // azimute alvo
long ELgp = 0;  // elevação alvo
bool movendo = false;
int sentidoMov = 0;   // sentido em que o motor está girando (+1, -1 ou 0 = parado)
bool parada = false;  // true depois do comando S: motor fica desligado até chegar novo alvo
byte falha = 0;       // código da falha (0 = sem falha, 1 = leitura do pot fora da faixa)
byte pwmAtual = 0;    // PWM aplicado ao motor (0 = desligado), mostrado no visor (diagnóstico D1)

// ---------------- Estado da operação (para o visor) ----------------
bool emRastreio = false;      // último comando de movimento foi um alvo az:el
bool park = false;            // último comando de movimento foi um estacionamento (N, SE, SD)
bool houveCmd = false;        // já recebeu algum comando válido desde que ligou
unsigned long tUltCmd = 0;    // momento do último comando válido
byte aviso = 0;               // aviso em exibição: 0 = nenhum, 1 = alvo AZ fora, 2 = comando inválido
unsigned long tAlerta = 0;    // momento em que o aviso começou
long azRecusado = 0;          // valor do azimute recusado (aviso 1)

char rxBuf[16];       // buffer de recepção serial (maior comando válido: "-270:-10")
byte rxLen = 0;
bool rxDescartando = false;
unsigned long tUltChar = 0;
unsigned long tOled = 0;
unsigned long tReport = 0;
bool oledOk = false;

// ---------------- PID ----------------
const double Kp = 1;    // ganho proporcional
const double Ki = 0.1;  // ganho integral
const double Kd = 0.1;  // ganho derivativo
double Setpoint, Input, Output;
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

Adafruit_SSD1306 display = Adafruit_SSD1306(128, 64, &Wire);

// =====================================================================

long lerAzimute() {
  long soma = 0;
  for (byte i = 0; i < 8; i++) soma += analogRead(pin2); // média de 8 leituras (~1 ms)
  float pot = soma / 8.0;
  return lround(360.0 * (pot - Pot180n) / (Pot180p - Pot180n) - 180.0);
}

void enviaPosicao() {
  Serial.print(F("POS "));
  Serial.print(Azr);
  Serial.print(' ');
  Serial.println(Elr);
  tReport = millis();
}

void enviaVersao() {
  Serial.println(F("VER " VERSAO));
}

void enviaErro() {
  Serial.print(F("ERR "));
  Serial.println(falha);
}

void entraFalha(byte codigo) {   // o motor é desligado pelo controlaMotor, na mesma passada
  falha = codigo;
  enviaErro();
}

bool potForaDaFaixa() {          // fio do pot aberto ou em curto: leitura perto de 0 ou de 1023
  return Azr < AZmin - AZ_FOLGA_FALHA || Azr > AZmax + AZ_FOLGA_FALHA;
}

void registraComando() {        // comando válido recebido: acende o indicador PC
  houveCmd = true;
  tUltCmd = millis();
}

void avisa(byte codigo) {      // liga um aviso no visor (A1 ou A2) por T_ALERTA ms
  aviso = codigo;
  tAlerta = millis();
}

void processaComando(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;          // ignora espaços à esquerda
  char *fim = cmd + strlen(cmd);
  while (fim > cmd && (fim[-1] == ' ' || fim[-1] == '\t')) *--fim = '\0'; // e à direita
  for (char *p = cmd; *p; p++) *p = toupper(*p);   // aceita maiúsculas ou minúsculas

  if (*cmd == '\0') return;

  if (strcmp_P(cmd, PSTR("?")) == 0) { registraComando(); enviaPosicao(); return; }
  if (strcmp_P(cmd, PSTR("V")) == 0) { registraComando(); enviaVersao(); return; }

  if (strcmp_P(cmd, PSTR("S")) == 0) {     // parar
    registraComando();
    AZgp = Azr;                    // o alvo passa a ser a posição atual
    parada = true;
    emRastreio = false;            // parada pelo operador
    park = false;
    if (!movendo) enviaPosicao();  // se estava girando, o controlaMotor envia POS ao parar
    return;
  }
  if (strcmp_P(cmd, PSTR("R")) == 0 || strcmp_P(cmd, PSTR("RST")) == 0) {   // limpar falha
    registraComando();
    if (falha != 0) {
      falha = 0;
      AZgp = Azr;      // não retoma o movimento antigo sozinho
      parada = true;   // espera um alvo novo
      emRastreio = false;
      park = false;
    }
    enviaPosicao();
    return;
  }
  if (falha != 0) { registraComando(); enviaErro(); return; }  // em falha, alvos são ignorados e respondidos com ERR

  if (strcmp_P(cmd, PSTR("N")) == 0 || strcmp_P(cmd, PSTR("PNN")) == 0)       { AZgp = 0;    ELgp = 0; park = true; }
  else if (strcmp_P(cmd, PSTR("SE")) == 0 || strcmp_P(cmd, PSTR("PSE")) == 0) { AZgp = -180; ELgp = 0; park = true; }
  else if (strcmp_P(cmd, PSTR("SD")) == 0 || strcmp_P(cmd, PSTR("PSD")) == 0) { AZgp = 180;  ELgp = 0; park = true; }
  else {
    char *sep = strchr(cmd, ':');
    if (sep == NULL) { avisa(2); return; }   // formato inválido: ignora (aviso A2)
    *sep = '\0';
    char *fimAz, *fimEl;
    long az = strtol(cmd, &fimAz, 10);
    long el = strtol(sep + 1, &fimEl, 10);
    if (fimAz == cmd || *fimAz != '\0' ||                // azimute não numérico
        fimEl == sep + 1 || *fimEl != '\0') {            // elevação não numérica
      avisa(2);
      return;
    }
    registraComando();                       // o PC está se comunicando, mesmo que o alvo seja recusado
    if (az < AZmin || az > AZmax) {          // azimute fora da faixa: ignora (aviso A1)
      azRecusado = az;
      avisa(1);
      return;
    }
    if (el < ELmin || el > ELmax) { avisa(2); return; }  // elevação fora da faixa (aviso A2)
    AZgp = az;
    ELgp = el;
    park = false;
  }
  registraComando();
  emRastreio = !park;        // alvo az:el = rastreio; estacionamento = fora de rastreio
  aviso = 0;                 // um alvo válido encerra o aviso anterior
  parada = false;  // alvo válido: libera o motor depois de um S
  Elr = ELgp;      // provisório, até existir pot de elevação
  enviaPosicao();  // confirma o recebimento do alvo
}

void leSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    tUltChar = millis();
    if (c == '\n' || c == '\r') {
      if (rxLen > 0 && !rxDescartando) { rxBuf[rxLen] = '\0'; processaComando(rxBuf); }
      rxLen = 0;
      rxDescartando = false;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;              // mensagem longa demais: descarta até o fim dela
      rxDescartando = true;
    }
  }
  // Compatibilidade: mensagem sem terminador termina por silêncio
  if ((rxLen > 0 || rxDescartando) && millis() - tUltChar > T_GAP) {
    if (rxLen > 0 && !rxDescartando) { rxBuf[rxLen] = '\0'; processaComando(rxBuf); }
    rxLen = 0;
    rxDescartando = false;
  }
}

void controlaMotor() {
  if (falha == 0 && potForaDaFaixa()) entraFalha(1);   // leitura do pot fora da faixa

  long alvo = constrain(AZgp, AZmin, AZmax);
  long delt = alvo - Azr;                        // erro (alvo - rotor)

  int sentido = 0;                               // +1, -1 ou 0 (parado)
  if (sentidoMov == 0) {
    // parado: só parte se o erro passar do limiar de partida (evita liga-desliga pelo ruído)
    if (labs(delt) > tolPartida) sentido = (delt > 0) ? 1 : -1;
  } else {
    // girando: continua enquanto o alvo estiver à frente, no mesmo sentido.
    // Para quando o erro chega a zero ou troca de sinal (alcançou ou passou do alvo).
    if (delt * sentidoMov > 0) sentido = sentidoMov;
  }
  if (sentido > 0 && Azr >= AZcorteMax) sentido = 0;  // limites de curso
  if (sentido < 0 && Azr <= AZcorteMin) sentido = 0;
  if (parada) sentido = 0;                       // comando S: motor fica desligado
  if (falha != 0) sentido = 0;                   // falha: motor desligado

  if (sentido == 0) {
    myPID.SetMode(MANUAL);   // congela o PID e zera a saída enquanto parado
    Output = 0;
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    pwmAtual = 0;
  } else {
    Input = Azr;
    Setpoint = alvo;
    myPID.SetMode(AUTOMATIC); // ao retomar, reinicia o integrador a partir de Output = 0
    myPID.Compute();
    long vel = constrain(labs((long)Output), (long)vmin, 255L);  // PWM aplicado
    if (sentido > 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
    else             { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
    analogWrite(ENA, vel);
    pwmAtual = vel;
  }

  bool estavaMovendo = movendo;
  sentidoMov = sentido;
  movendo = (sentido != 0);
  if (estavaMovendo && !movendo) enviaPosicao();   // parou: alvo, limite, S ou falha
}

// =====================================================================
// Visor OLED (128 x 64). Fonte tamanho 1 = 6x8 px por caractere; 2 = 12x16; 3 = 18x24.
// Os textos fixos ficam em F("..."), na memória de programa, e são escritos direto no
// visor, sem montar textos em buffers: assim não gastam RAM.

bool pcAtivo() {
  return houveCmd && (millis() - tUltCmd < T_PC);
}

void desenhaAbertura() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(4, 8);
  display.print(F("PT2ATC-RTR"));
  display.drawFastHLine(14, 29, 100, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(25, 36);
  display.print(F("firmware " VERSAO_CURTA));
  display.setCursor(40, 50);
  display.print(F("9600 bps"));
  display.display();
}

// Linha de estado. A ordem dos testes é a ordem de prioridade:
// primeiro os alertas (linha invertida), depois os estados normais.
void desenhaEstado() {
  uint16_t cor = SSD1306_WHITE;
  if (falha != 0 || aviso != 0) {                 // alerta: fundo aceso, texto apagado
    display.fillRect(0, 0, 128, 9, SSD1306_WHITE);
    cor = SSD1306_BLACK;
  } else {
    display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
  }
  display.setTextColor(cor);
  display.setCursor(1, 1);
  if (falha != 0) {
    display.print('E');                           // E1 = o mesmo código do "ERR 1" da serial
    display.print(falha);
    if (falha == 1) display.print(F(" POT"));
  }
  else if (aviso == 1) { display.print(F("A1 ")); display.print(azRecusado); }
  else if (aviso == 2)   display.print(F("A2 CMD"));
  else if (parada)       display.print(F("PARADA"));
  else if (park)         display.print(F("PARK"));
  else if (movendo)    { display.print(F("PWM ")); display.print(pwmAtual); }  // diagnóstico D1
  else if (emRastreio)   display.print(F("NO ALVO"));
  else                   display.print(F("PARADO"));

  display.setCursor(104, 1);                      // indicador PC
  display.print(F("PC"));
  if (pcAtivo()) display.fillCircle(123, 4, 2, cor);
  else           display.drawCircle(123, 4, 2, cor);
  display.setTextColor(SSD1306_WHITE);
}

void desenhaOperacao() {
  display.clearDisplay();
  display.setTextSize(1);
  desenhaEstado();

  // Posição do rotor
  display.setCursor(0, 20);
  display.print(F("AZ"));
  display.setTextSize(3);
  display.setCursor(18, 15);
  display.print(Azr);

  // Linha do alvo
  display.setTextSize(2);
  display.setCursor(18, 45);
  if (aviso == 1) {
    display.print('x');                           // alvo recusado
    display.print(azRecusado);
  } else {
    if (sentidoMov > 0)      display.write(0x10); // seta para a direita: azimute aumentando
    else if (sentidoMov < 0) display.write(0x11); // seta para a esquerda: azimute diminuindo
    else                     display.print('=');  // parado
    display.print(AZgp);
  }

  display.display();
}

void atualizaOled() {
  if (!oledOk) return;
  if (millis() < T_SPLASH) desenhaAbertura();
  else                     desenhaOperacao();
}

// =====================================================================

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);

  Serial.begin(9600);

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C); // 128x64, endereço 0x3C
  if (oledOk) {
    display.cp437(true);       // tabela de caracteres correta (setas)
    display.setTextWrap(false);
    desenhaAbertura();
  }

  myPID.SetOutputLimits(-255, 255);
  myPID.SetSampleTime(20);
  myPID.SetMode(MANUAL);

  Azr = lerAzimute();
  AZgp = IR_PARA_NORTE_NO_BOOT ? 0 : Azr;  // ao reiniciar, mantém a posição atual
  ELgp = 0;
  Elr = ELgp;
  enviaVersao();                            // identifica o código gravado na placa
  enviaPosicao();                           // primeira linha: sinal de "pronto"
  if (potForaDaFaixa()) entraFalha(1);      // verifica o pot antes de qualquer movimento
}

void loop() {
  leSerial();

  Azr = lerAzimute();

  controlaMotor();

  if (movendo && T_REPORT > 0 && millis() - tReport >= T_REPORT) enviaPosicao();

  if (aviso != 0 && millis() - tAlerta >= T_ALERTA) aviso = 0;

  if (millis() - tOled >= T_OLED) {
    tOled = millis();
    atualizaOled();
  }
}


