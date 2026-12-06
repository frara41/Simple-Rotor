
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

   Visor OLED (F4):
   - abertura (T_SPLASH ms, sem travar o controle): PT2ATC-RTR, versão curta e 9600 bps;
   - linha de cima: estado à esquerda; "PC" e um círculo à direita (cheio se chegou um
     comando válido nos últimos T_PC ms);
   - colunas AZ e EL: posição em fonte grande (-270..270) e, abaixo, a linha do alvo
     (seta para a direita/esquerda se o azimute vai aumentar/diminuir, "=" se parado);
     a coluna EL mostra "--" e "alvo nn" enquanto TEM_EL = false;
   - faixa de baixo: barra de curso de -270 a +270 (traço = alvo, triângulo = rotor).
   Estados: PARADO, GIRANDO, NO ALVO, PARK N, PARK S-E, PARK S-D, PARADA (depois do S).
   Alertas (linha de cima invertida), por prioridade: FALHA n POT (até o R),
   AZ xxx FORA / EL xx FORA (alvo recusado, T_ALERTA ms ou até um alvo válido),
   CMD INVALIDO (idem), LIMITE AZ (parado no limite de curso), SEM PC nnn s (em rastreio).

   No Arduino Uno/Nano: A4 = SDA, A5 = SCL; o display funcionou com 3,3 V.
*/

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <PID_v1.h>
#include <math.h>

#define VERSAO_CURTA "V0.4"                                // atualize a cada alteração do código
#define VERSAO "PT2ATC-RTR  " VERSAO_CURTA " 20261206"     // linha VER (nome, versão e data)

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
const bool TEM_EL = false; // true quando existir o eixo de elevação (o visor passa a mostrar Elr)

// ---------------- Ajustes de operação ----------------
const int vmin = 120;                 // velocidade (PWM) mínima
const int tolPartida = 3;             // erro mínimo (graus) para o motor partir quando parado
const long AZ_FOLGA_FALHA = 20;       // leitura além de AZmin/AZmax + esta folga = falha do pot
const long AZcorteMin = -270;         // onde o motor é cortado (ajustar para dentro se o
const long AZcorteMax = 270;          //   rotor passar do ponto por inércia)
const unsigned long T_OLED = 250;     // ms entre atualizações do OLED
const unsigned long T_SPLASH = 2000;  // ms de exibição da tela de abertura
const unsigned long T_PC = 30000;     // ms sem comandos para apagar o indicador PC / alertar "SEM PC"
const unsigned long T_ALERTA = 5000;  // ms de exibição dos alertas de comando (FORA, INVALIDO)
const unsigned long T_REPORT = 1000;  // ms entre envios de posição com o motor girando (0 = desliga)
const unsigned long T_GAP = 30;       // ms de silêncio que encerram uma mensagem sem '\n'
const bool IR_PARA_NORTE_NO_BOOT = false; // true = comportamento antigo (vai para 0 ao reiniciar)

// ---------------- Estado ----------------
long Azr = 0;   // azimute do rotor (-270..270)
long Azr2 = 0;  // azimute do rotor (0..359)
long Elr = 0;   // elevação do rotor (provisório: repete o alvo)
long AZgp = 0;  // azimute alvo
long ELgp = 0;  // elevação alvo
long delt = 0;  // erro (alvo - rotor)
long vel = 0;   // PWM aplicado
bool movendo = false;
int sentidoMov = 0;   // sentido em que o motor está girando (+1, -1 ou 0 = parado)
bool parada = false;  // true depois do comando S: motor fica desligado até chegar novo alvo
byte falha = 0;       // código da falha (0 = sem falha, 1 = leitura do pot fora da faixa)
bool limiteAtivo = false; // motor impedido de seguir por estar no limite de curso

// ---------------- Estado da operação (para o visor) ----------------
bool emRastreio = false;      // último comando de movimento foi um alvo az:el
char park = 0;                // 'N', 'E' (S-esq), 'D' (S-dir) ou 0
bool houveCmd = false;        // já recebeu algum comando válido desde que ligou
unsigned long tUltCmd = 0;    // momento do último comando válido
bool alertaAtivo = false;     // alerta de comando (FORA / INVALIDO) em exibição
char alertaTxt[18];           // texto do alerta
unsigned long tAlerta = 0;
char recusaEixo = 0;          // 'A' ou 'E' quando o alerta é de alvo recusado; 0 nos demais
long valorRecusado = 0;

char rxBuf[24];       // buffer de recepção serial
byte rxLen = 0;
bool rxDescartando = false;
unsigned long tUltChar = 0;
unsigned long tOled = 0;
unsigned long tReport = 0;
bool oledOk = false;

// ---------------- PID ----------------
double Kp = 1;    // ganho proporcional
double Ki = 0.1;  // ganho integral
double Kd = 0.1;  // ganho derivativo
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

void mostraAlerta(const char *txt, char eixo, long valor) {
  strncpy(alertaTxt, txt, sizeof(alertaTxt) - 1);
  alertaTxt[sizeof(alertaTxt) - 1] = '\0';
  recusaEixo = eixo;
  valorRecusado = valor;
  alertaAtivo = true;
  tAlerta = millis();
}

void processaComando(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;          // ignora espaços à esquerda
  char *fim = cmd + strlen(cmd);
  while (fim > cmd && (fim[-1] == ' ' || fim[-1] == '\t')) *--fim = '\0'; // e à direita
  for (char *p = cmd; *p; p++) *p = toupper(*p);   // aceita maiúsculas ou minúsculas

  if (*cmd == '\0') return;

  if (strcmp(cmd, "?") == 0) { registraComando(); enviaPosicao(); return; }
  if (strcmp(cmd, "V") == 0) { registraComando(); enviaVersao(); return; }

  if (strcmp(cmd, "S") == 0) {     // parar
    registraComando();
    AZgp = Azr;                    // o alvo passa a ser a posição atual
    parada = true;
    emRastreio = false;            // parada pelo operador: sem alerta "SEM PC"
    park = 0;
    if (!movendo) enviaPosicao();  // se estava girando, o controlaMotor envia POS ao parar
    return;
  }
  if (strcmp(cmd, "R") == 0 || strcmp(cmd, "RST") == 0) {   // limpar falha
    registraComando();
    if (falha != 0) {
      falha = 0;
      AZgp = Azr;      // não retoma o movimento antigo sozinho
      parada = true;   // espera um alvo novo
      emRastreio = false;
      park = 0;
    }
    enviaPosicao();
    return;
  }
  if (falha != 0) { registraComando(); enviaErro(); return; }  // em falha, alvos são ignorados e respondidos com ERR

  if (strcmp(cmd, "N") == 0 || strcmp(cmd, "PNN") == 0)       { AZgp = 0;    ELgp = 0; park = 'N'; }
  else if (strcmp(cmd, "SE") == 0 || strcmp(cmd, "PSE") == 0) { AZgp = -180; ELgp = 0; park = 'E'; }
  else if (strcmp(cmd, "SD") == 0 || strcmp(cmd, "PSD") == 0) { AZgp = 180;  ELgp = 0; park = 'D'; }
  else {
    char *sep = strchr(cmd, ':');
    if (sep == NULL) { mostraAlerta("CMD INVALIDO", 0, 0); return; }   // formato inválido: ignora
    *sep = '\0';
    char *fimAz, *fimEl;
    long az = strtol(cmd, &fimAz, 10);
    long el = strtol(sep + 1, &fimEl, 10);
    if (fimAz == cmd || *fimAz != '\0' ||                // azimute não numérico
        fimEl == sep + 1 || *fimEl != '\0') {            // elevação não numérica
      mostraAlerta("CMD INVALIDO", 0, 0);
      return;
    }
    registraComando();                       // o PC está se comunicando, mesmo que o alvo seja recusado
    char txt[18];
    if (az < AZmin || az > AZmax) {          // fora da faixa: ignora e avisa no visor
      snprintf(txt, sizeof(txt), "AZ %ld FORA", az);
      mostraAlerta(txt, 'A', az);
      return;
    }
    if (el < ELmin || el > ELmax) {
      snprintf(txt, sizeof(txt), "EL %ld FORA", el);
      mostraAlerta(txt, 'E', el);
      return;
    }
    AZgp = az;
    ELgp = el;
    park = 0;
  }
  registraComando();
  emRastreio = (park == 0);  // alvo az:el = rastreio; estacionamento = fora de rastreio
  alertaAtivo = false;       // um alvo válido encerra o alerta anterior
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
  delt = alvo - Azr;

  int sentido = 0;                               // +1, -1 ou 0 (parado)
  if (sentidoMov == 0) {
    // parado: só parte se o erro passar do limiar de partida (evita liga-desliga pelo ruído)
    if (labs(delt) > tolPartida) sentido = (delt > 0) ? 1 : -1;
  } else {
    // girando: continua enquanto o alvo estiver à frente, no mesmo sentido.
    // Para quando o erro chega a zero ou troca de sinal (alcançou ou passou do alvo).
    if (delt * sentidoMov > 0) sentido = sentidoMov;
  }
  bool noLimite = (sentido > 0 && Azr >= AZcorteMax) ||   // limites de curso
                  (sentido < 0 && Azr <= AZcorteMin);
  if (noLimite) sentido = 0;
  limiteAtivo = noLimite && !parada && falha == 0;  // para o visor: parado pelo limite
  if (parada) sentido = 0;                       // comando S: motor fica desligado
  if (falha != 0) sentido = 0;                   // falha: motor desligado

  if (sentido == 0) {
    myPID.SetMode(MANUAL);   // congela o PID e zera a saída enquanto parado
    Output = 0;
    vel = 0;
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  } else {
    Input = Azr;
    Setpoint = alvo;
    myPID.SetMode(AUTOMATIC); // ao retomar, reinicia o integrador a partir de Output = 0
    myPID.Compute();
    vel = constrain(labs((long)Output), (long)vmin, 255L);
    if (sentido > 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
    else             { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
    analogWrite(ENA, vel);
  }

  bool estavaMovendo = movendo;
  sentidoMov = sentido;
  movendo = (sentido != 0);
  if (estavaMovendo && !movendo) enviaPosicao();   // parou: alvo, limite, S ou falha
}

// =====================================================================
// Visor OLED (128 x 64). Fonte tamanho 1 = 6x8 px por caractere; tamanho 2 = 12x16 px.

bool pcAtivo() {
  return houveCmd && (millis() - tUltCmd < T_PC);
}

// Texto da linha de estado; 'inverte' = true para alertas (fundo aceso).
// A ordem dos testes é a ordem de prioridade.
void textoEstado(char *buf, size_t n, bool &inverte) {
  inverte = true;
  if (falha != 0) {
    if (falha == 1) snprintf(buf, n, "FALHA 1 POT");
    else            snprintf(buf, n, "FALHA %d", falha);
    return;
  }
  if (alertaAtivo) { strncpy(buf, alertaTxt, n - 1); buf[n - 1] = '\0'; return; }
  if (limiteAtivo) { strncpy(buf, "LIMITE AZ", n - 1); buf[n - 1] = '\0'; return; }
  if (emRastreio && !pcAtivo()) {
    unsigned long s = (millis() - tUltCmd) / 1000;
    if (s > 999) s = 999;
    snprintf(buf, n, "SEM PC %lus", s);
    return;
  }
  inverte = false;
  const char *t;
  if (parada)           t = "PARADA";
  else if (park == 'N') t = "PARK N";
  else if (park == 'E') t = "PARK S-E";
  else if (park == 'D') t = "PARK S-D";
  else if (movendo)     t = "GIRANDO";
  else if (emRastreio)  t = "NO ALVO";
  else                  t = "PARADO";
  strncpy(buf, t, n - 1);
  buf[n - 1] = '\0';
}

int xCurso(long az) {                 // posição horizontal na barra de curso: -270 -> 4, +270 -> 124
  az = constrain(az, AZmin, AZmax);
  return 64 + (int)(az * 2 / 9);      // 120 px para 540 graus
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

void desenhaOperacao() {
  char buf[22];
  bool inv;
  textoEstado(buf, sizeof(buf), inv);

  display.clearDisplay();
  display.setTextSize(1);

  // Linha de estado + indicador PC
  uint16_t cor = SSD1306_WHITE;
  if (inv) {
    display.fillRect(0, 0, 128, 9, SSD1306_WHITE);
    cor = SSD1306_BLACK;
  } else {
    display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
  }
  display.setTextColor(cor);
  display.setCursor(1, 1);
  display.print(buf);
  display.setCursor(104, 1);
  display.print(F("PC"));
  if (pcAtivo()) display.fillCircle(123, 4, 2, cor);
  else           display.drawCircle(123, 4, 2, cor);
  display.setTextColor(SSD1306_WHITE);

  // Coluna de azimute
  display.drawFastVLine(64, 13, 30, SSD1306_WHITE);
  display.setCursor(0, 13);
  display.print(F("AZ"));
  display.setTextSize(2);
  display.setCursor(14, 15);
  display.print(Azr);
  display.setTextSize(1);
  display.setCursor(14, 33);
  if (alertaAtivo && recusaEixo == 'A') {
    display.print('x');                            // alvo recusado
    display.print(valorRecusado);
  } else {
    if (sentidoMov > 0)      display.write(0x10);  // seta para a direita: azimute aumentando
    else if (sentidoMov < 0) display.write(0x11);  // seta para a esquerda: azimute diminuindo
    else                     display.print('=');   // parado
    display.print(AZgp);
  }

  // Coluna de elevação
  display.setCursor(67, 13);
  display.print(F("EL"));
  display.setTextSize(2);
  display.setCursor(81, 15);
  if (TEM_EL) display.print(Elr);
  else        display.print(F("--"));
  display.setTextSize(1);
  display.setCursor(81, 33);
  if (alertaAtivo && recusaEixo == 'E') {
    display.print('x');
    display.print(valorRecusado);
  } else if (TEM_EL) {
    if (ELgp > Elr)      display.write(0x1E);      // seta para cima
    else if (ELgp < Elr) display.write(0x1F);      // seta para baixo
    else                 display.print('=');
    display.print(ELgp);
  } else {
    display.print(F("alvo "));
    display.print(ELgp);
  }

  // Barra de curso do azimute
  display.drawFastHLine(4, 50, 121, SSD1306_WHITE);
  const int marcas[] = { -270, 0, 270 };
  for (byte i = 0; i < 3; i++) display.drawFastVLine(xCurso(marcas[i]), 47, 7, SSD1306_WHITE);
  const int marquinhas[] = { -180, -90, 90, 180 };
  for (byte i = 0; i < 4; i++) display.drawFastVLine(xCurso(marquinhas[i]), 48, 5, SSD1306_WHITE);
  display.drawFastVLine(xCurso(AZgp), 44, 6, SSD1306_WHITE);             // alvo
  int xr = xCurso(Azr);
  display.fillTriangle(xr, 51, xr - 3, 56, xr + 3, 56, SSD1306_WHITE);   // rotor
  display.setCursor(0, 57);   display.print(F("-270"));
  display.setCursor(61, 57);  display.print('0');
  display.setCursor(110, 57); display.print(F("270"));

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
  Azr2 = (Azr >= 0) ? Azr : Azr + 360;      // formato 0..359 (para uso futuro / OLED)

  controlaMotor();

  if (movendo && T_REPORT > 0 && millis() - tReport >= T_REPORT) enviaPosicao();

  if (alertaAtivo && millis() - tAlerta >= T_ALERTA) alertaAtivo = false;

  if (millis() - tOled >= T_OLED) {
    tOled = millis();
    atualizaOled();
  }
}


