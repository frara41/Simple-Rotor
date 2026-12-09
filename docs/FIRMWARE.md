# Firmware (Arduino) - mudanças planejadas

Arquivo: SRC/INO/PT2ATC_RTR/PT2ATC_RTR.ino. Base: tag v1.0-operacional.
Esta versão controla só o azimute. Regras gerais de trabalho: ver ROADMAP.md.


## 1. O que já está decidido e não deve ser alterado

- Protocolo serial atual: 9600 bps; comandos "az:el", PNN, PSE, PSD, "?" e V; respostas "POS az el" e "VER ...". Comandos novos são acréscimos. Os antigos continuam funcionando com o mesmo significado.
- A linha POS tem exatamente três campos ("POS az el"). Não acrescentar campos, porque o GPreader depende disso. Informação nova vai em linha nova, com palavra-chave própria (ex.: ERR).
- Comandos terminam em fim de linha. Mensagem sem terminador também é aceita, encerrada por 30 ms de silêncio (compatibilidade).
- Azimute no formato do rotor, de -270 a +270 graus. A conversão do formato 0-360 do Gpredict é feita no Python.
- Alvo fora da faixa é recusado, e não limitado ao extremo.
- Observação importante:  os limites de  -270 a +270 graus são limites de segurança. Fisicamente o rotor já foi testado e funciona com azimutes de -360 a + 360 graus.
- Ao ligar ou reiniciar, o alvo é a posição atual: o rotor não se move sozinho.
- Leitura serial não bloqueante, sem objetos String e sem delay() no laço principal.
- A decisão de ligar, desligar e o sentido do motor fica num único lugar, controlaMotor(). As proteções novas entram ali.
- PID com Input = posição medida e Setpoint = alvo, e em MANUAL com o motor parado.
- Não alterar pinos nem valores de calibração (Pot180n, Pot180p, AZmin, AZmax) sem pedido do mantenedor.
- Atualizar a constante VERSAO a cada mudança, para o comando V identificar o que está gravado na placa.
- Nome do sistema: PT2ATC-RTR.


## 2. Validação

Não fazer simulações para validar o código: nada de stubs da API do Arduino nem modelos do rotor. A validação é feita pelo mantenedor, na bancada e no rotor.

Única exceção: a renderização das telas do visor OLED no passo F4 (ver lá).

Em cada mudança, o Claude Code deve:

- revisar o código com atenção;
- se houver um compilador Arduino disponível, compilar só para checar erros;
- entregar um roteiro curto de teste de bancada: o que enviar pelo Monitor Serial e o que deve acontecer.


## 3. Passos, nesta ordem (um de cada vez, com OK do mantenedor)

### F1. Comandos simplificados e comando de parada

Novos comandos, aceitos em maiúsculas ou minúsculas:

- N: estacionar no Norte (0:0), o mesmo que PNN
- SE: estacionar no Sul pela esquerda (-180:0), o mesmo que PSE
- SD: estacionar no Sul pela direita (180:0), o mesmo que PSD
- S: parar. O alvo passa a ser a posição atual e o motor desliga. Responde com POS.
- R: limpar falha, o mesmo que RST (usado a partir de F2)

Continuam iguais: "az:el", "?" e V. PNN, PSE e PSD continuam aceitos.

O comando é reconhecido pela linha inteira, então S, SE e SD não se confundem. Observação: num terminal que envia letra por letra sem fim de linha, SE pode chegar como S seguido de E. O resultado é seguro (o rotor para), mas no Monitor Serial use a opção "Nova linha".

Atualizar o comentário de protocolo no início do arquivo.

Teste: enviar N, SE, SD, S (com o rotor girando), ? e V, e conferir as respostas e o movimento.

### F2. Proteções

Observação: considerar a Avaliação do item  "AF4", mas só implementar o que está em F2

a) Estado de falha (base para os itens seguintes)

- Criar uma variável com o código da falha (0 = sem falha) e uma função entraFalha(codigo), que desliga o motor, impede novos movimentos e envia "ERR codigo".
- Em falha, alvos recebidos são ignorados e respondidos com "ERR codigo". Os comandos ?, V, S e R continuam funcionando.
- R (ou RST) limpa a falha. Se a causa continuar, a falha volta na hora.

b) Leitura do pot fora da faixa (falha 1)

- Se a posição lida ficar abaixo de AZmin - 20 ou acima de AZmax + 20 graus, chamar entraFalha(1). A margem de 20 graus vira a constante AZ_FOLGA_FALHA.
- Verificar também no setup(), antes de qualquer movimento.
- Motivo: com o fio do pot aberto ou em curto, a leitura vai para perto de 0 ou de 1023. Com leitura 0, a posição calculada fica em torno de -602 graus. O motor gira para "+" sem parar, porque o teste do limite nunca é atingido, e o cabo torce. Isso também aconteceria ao ligar, porque o alvo inicial é a posição lida.
- Teste: com o motor parado, desconectar o fio do cursor do pot (A1). Esperado: ERR 1 e motor imóvel.

c) Limites de curso

- Manter o que já existe: o motor não continua além de AZmin/AZmax e pode sair do limite no sentido contrário.
- Separar dois limites. AZmin/AZmax continuam definindo os alvos aceitos (+-270). Novas constantes AZcorteMin/AZcorteMax definem onde o motor é cortado. Por padrão são iguais a +-270, e podem ser ajustadas alguns graus para dentro para compensar a inércia.
- Teste: enviar 270:0 e -270:0, medir quanto o rotor passa do ponto e ajustar AZcorteMin/AZcorteMax.

### F3. Correção do apontamento: parar ao passar do alvo

Hoje o motor para assim que o erro fica menor ou igual a tol (2 graus). Assim o rotor chega sempre por trás do alvo e fica cerca de 2 graus atrasado em relação ao satélite.

Nova regra:

- Partida: com o motor parado, só ligar se o erro for maior que um limiar de partida (constante tolPartida, valor inicial 3 graus, ajustável). Isso evita que o ruído da leitura faça o motor ligar e desligar perto do alvo.
- Parada: com o motor girando, parar quando o rotor alcançar ou passar do alvo, isto é, quando o erro (alvo - posição) chegar a zero ou trocar de sinal em relação ao sentido do movimento. Não parar mais pela tolerância.
- Novo alvo durante o movimento: se estiver à frente, no mesmo sentido, o motor continua. Se estiver para trás, o erro troca de sinal e o motor para. Depois só parte no outro sentido se o erro passar do limiar de partida.
- Os limites de curso e as proteções de F2 continuam valendo.
- A linha POS continua sendo enviada quando o motor para.

Teste: enviar alvos nos dois sentidos e conferir que o rotor para no alvo ou logo depois dele, sem ficar ligando e desligando.

### F4. Novo visor OLED

Visor SSD1306 de 128x64 pixels. A tela atual (PT2ATC-RTR / SAT> / RTR>) passa a ser assim:

Tela de abertura (cerca de 2 s ao ligar, sem travar o controle):

- PT2ATC-RTR em fonte grande, centralizado, com uma linha abaixo
- "firmware" seguido da versão curta, e "9600 bps", em fonte pequena

Tela de operação:

- Linha de cima, em fonte pequena: o estado à esquerda; à direita, "PC" e um círculo. O círculo fica cheio se chegou um comando válido nos últimos 30 s (constante T_PC) e vazio se não chegou.
- Coluna da esquerda: "AZ" e a posição do rotor em fonte grande, no formato -270 a +270. Abaixo, em fonte pequena, a linha do alvo: uma seta para a direita se o azimute vai aumentar, para a esquerda se vai diminuir, ou "=" se o rotor está parado no alvo, seguida do valor do alvo.
- Coluna da direita: "EL". Enquanto não houver eixo de elevação (constante TEM_EL = false), mostrar "--" em fonte grande e "alvo nn" em fonte pequena.
- Faixa de baixo: barra de curso de -270 a +270. Marcas maiores em -270, 0 e +270 e menores a cada 90 graus. Um traço acima da linha marca o alvo e um triângulo abaixo marca o rotor.

Estados normais: PARADO, GIRANDO, NO ALVO, PARK N, PARK S-E, PARK S-D e PARADA (depois do comando S).

Alertas: aparecem com a linha de estado invertida (fundo aceso). Em ordem de prioridade:

1. FALHA 1 POT: até o comando R.
2. AZ xxx FORA: alvo recusado. Na linha do alvo aparece "x" seguido do valor recusado, enquanto o número grande e a barra continuam mostrando a posição real e o último alvo válido. Dura 5 s ou até chegar um alvo válido.
3. CMD INVALIDO: mesma duração.
4. LIMITE AZ: enquanto o motor estiver parado no limite de curso.
5. SEM PC nnn s: em rastreio e sem comandos há mais de T_PC. O tempo conta desde o último comando.

Detalhes técnicos:

- usar display.cp437(true) para as setas e display.setTextWrap(false);
- manter a atualização a cada 250 ms;
- os números grandes não devem encostar nos rótulos AZ e EL;
- os textos dos alertas devem caber antes do indicador PC (cerca de 17 caracteres);
- ao compilar, conferir que as variáveis globais ficam bem abaixo de cerca de 900 bytes, porque o visor precisa de 1 KB de RAM livre.

Renderização das telas (única simulação permitida):

- Antes de entregar o código, gerar imagens das telas para o mantenedor conferir o layout.
- Compilar as funções de desenho do próprio firmware com a biblioteca Adafruit_GFX real, desenhando num buffer de 128x64 em vez do visor, e converter o buffer em imagem (PNG) ampliada.
- Gerar uma imagem para cada situação: abertura, PARADO, GIRANDO nos dois sentidos, NO ALVO, PARK N, PARADA, FALHA 1 POT, AZ 285 FORA, CMD INVALIDO, LIMITE AZ e SEM PC.
- Para chegar a cada situação, basta definir diretamente as variáveis de estado (posição, alvo, falha, alerta). Não simular o rotor, o motor nem a serial.
- Os arquivos dessa renderização ficam fora do repositório; só o código do firmware é entregue.

Teste na bancada: conferir cada estado e alerta no visor real: ligar, enviar alvos, enviar 285:0 (recusado), enviar texto inválido, esperar 30 s sem comandos durante um rastreio e desconectar o pot.


### F4.1. Visor simplificado (economia de RAM)

A versão do F4 compilou com 869 bytes de variáveis globais, deixando pouca pilha livre além do 1 KB do visor. O visor foi simplificado:

- Mantidos: tela de abertura, linha de estado com o indicador PC, "AZ" e a posição em fonte 3x, e a linha do alvo (seta ou "=" seguido do valor) em fonte 2x.
- Removidos: coluna EL (não há eixo de elevação), barra de curso com marcas, alerta LIMITE AZ, alerta SEM PC e a distinção PARK N / S-E / S-D (o destino aparece na linha do alvo).
- Estados: PARADO, GIRANDO, NO ALVO, PARK e PARADA.
- Alertas (linha de estado invertida), em ordem de prioridade:
  - E1 POT: falha 1, o mesmo código do "ERR 1" da serial, até o R. E2, E3... ficam reservados para os próximos códigos de falha.
  - A1 nnn: alvo de azimute fora da faixa (nnn = valor recusado; a linha do alvo mostra "x" e o valor). Dura T_ALERTA (5 s) ou até chegar um alvo válido.
  - A2 CMD: comando inválido ou elevação fora da faixa. Mesma duração.
- Os textos ficam em F("...") e são escritos direto no visor, sem buffers e sem snprintf.

### F4.2. Economia de RAM no restante do código

Sem mudança de comportamento: nomes de comando comparados com strcmp_P/PSTR (ficam na memória de programa), Kp/Ki/Kd constantes, delt e vel como variáveis locais do controlaMotor(), remoção de Azr2 (não usada) e rxBuf de 24 para 16 bytes (o maior comando válido, "-270:-10", tem 8 caracteres).

### D1. Diagnóstico: PWM do motor no visor

Motivo: em duas ocasiões o rotor recebeu alvos (visíveis no Gpredict e no visor, com a seta na linha do alvo), mas não se moveu, e o delta chegou a 30 graus. A seta indica que o firmware estava comandando o motor. Hipóteses: ponto duro nos mancais (torque insuficiente), mau contato na alimentação do motor ou bug.

- Com o motor girando, a linha de estado mostra "PWM nnn" (PWM aplicado em ENA, de 0 a 255) no lugar de "GIRANDO". Os outros estados e alertas não mudam.
- Nova variável global pwmAtual (1 byte), atualizada no controlaMotor().
- Observação: com Kp = 1, a saída do PID só passa de vmin (120) com erro acima de 120 graus. Assim, no rastreio o motor parte sempre com PWM 120, e com o rotor travado só a parte integral aumenta o PWM, devagar (cerca de 0,1 x erro por segundo).
- Uso: no próximo travamento, anotar o PWM do visor e a corrente do motor (amperímetro em série). PWM alto e corrente alta: travamento mecânico. PWM presente e corrente perto de zero: mau contato ou ponte H.
- Teste: enviar alvos de 5 em 5 graus pelo curso todo, anotando o PWM e a corrente em cada passo, para localizar o ponto duro.

## 4. Protocolo depois destes passos

PC para Arduino (terminar com fim de linha):

- az:el - alvo (az de -270 a 270)
- N ou PNN, SE ou PSE, SD ou PSD - estacionamentos
- S - parar
- R ou RST - limpar falha
- ? - posição
- V - versão

Arduino para PC:

- VER nome e versão - ao ligar e em resposta a V
- POS az el - ao ligar, em resposta a ?, ao aceitar um alvo, ao parar e periodicamente com o motor girando
- ERR codigo - ao entrar em falha e em resposta a alvos recebidos durante a falha. Código 1 = leitura do pot fora da faixa. Os outros códigos ficam reservados.




### AF4. Avaliação Fdos limites de curso e plano de correções:

Firmware avaliado: SRC/INO/PT2ATC_RTR/PT2ATC_RTR.ino (PT2ATC-RTR V0.0 20261203) – 03/12/2026

##Parte 1 – Avaliação
Conclusão: sim, os limites de curso estão implementados em PT2ATC_RTR.ino, mas só em software. O outro sketch, RotorPotCall.ino, é apenas para calibração e não tem limites, o que é esperado.
O que já está feito (azimute, -270° a +270°)
Camada
Onde
O que faz
1. Validação do comando
linha 141
Um alvo az:el fora de AZmin..AZmax ou ELmin..ELmax é ignorado.
2. Saturação do alvo
linha 173
constrain(AZgp, AZmin, AZmax) também protege alvos internos, como os de parking e de boot.
3. Corte do motor
linhas 178-179
Se Azr >= AZmax, o motor não gira no sentido positivo. Se Azr <= AZmin, não gira no negativo. Ainda dá para sair do limite no sentido contrário.
4. Aviso
linha 201
Envia POS quando o rotor para, inclusive quando para no limite.
A decisão do motor fica num único ponto (controlaMotor), o que corrige o bug da 4P2b em que o ; anulava o teste. A conversão do comentário confere: -270° dá pot ? 282,5 e +270° dá ? 741,5, com Pot180n=359 e Pot180p=665.
Pontos fracos
1. Falha do pot de posição (o mais grave). Se o fio do cursor ou o GND do pot2 abrir, a leitura vai para perto de 0 ou de 1023. Com leitura 0, Azr fica em cerca de -602°. O código manda girar para "+" e o teste Azr >= AZmax nunca é verdadeiro, então o motor gira sem parar e pode torcer o cabo.
Sugestão: se Azr sair de uma faixa plausível (por exemplo, abaixo de AZmin-20 ou acima de AZmax+20), parar o motor e entrar em estado de falha até reiniciar.
2. Não há detecção de travamento. Se o motor estiver energizado e Azr não mudar alguns graus em, digamos, 3 a 5 s (motor travado, eixo patinando, pot solto do eixo), nada interrompe o movimento.
Sugestão: um timeout que desliga o motor nesse caso.
3. Os limites dependem da polaridade estar certa. O código assume que IN1=LOW/IN2=HIGH faz Azr crescer (linha 194). Se o motor ou o pot forem ligados invertidos, o controle diverge e os testes das linhas 178-179 não seguram o rotor. Os itens 1 e 2 também cobririam esse caso.
4. Não há folga para inércia. O motor é cortado exatamente em ±270° com PWM mínimo de 120. Se o rotor passar do ponto por inércia, o código o traz de volta, mas o batente mecânico precisa aguentar alguns graus além. Se o curso mecânico for justo, convém um limite de software alguns graus antes do batente físico.
5. Não há chave de fim de curso física. Toda a proteção depende do pot. Para um rotor no campo, uma chave em série com o motor, ou lida numa entrada digital, é a proteção mais confiável.
6. Elevação. Só o alvo é validado. Não há motor nem pot de elevação nesta versão, então ainda não há limite de curso para ela. Isso está de acordo com o que o cabeçalho diz.
Resumo: o limite de curso funciona em operação normal. O que falta é proteção contra falhas: leitura do pot fora da faixa e motor travado.


## Parte 2 – Lista sequencial de correções
Ordem de aplicação. Cada passo compila e pode ser testado sozinho, sem depender dos seguintes. Cada passo será aplicado somente após sinalização.
1. Estado de falha (a base para os passos 2 a 4)
* O que muda: cria a variável falha (com um código do motivo) e uma função entraFalha(codigo). Ela desliga o motor, trava o controlaMotor() e avisa o PC.
* Serial: envia ERR <codigo>. Um comando novo, RST, limpa a falha. Enquanto houver falha, alvos novos são ignorados e o rotor responde ERR.
* OLED: mostra "FALHA" e o código.
* Teste: como ainda nada provoca falha, basta confirmar que o rotor continua funcionando como hoje e que RST responde.
2. Leitura do pot fora da faixa possível
* O que muda: se Azr ficar abaixo de AZmin - 20 ou acima de AZmax + 20, chama entraFalha(1). A margem de 20° vira uma constante, AZ_FOLGA_FALHA.
* Por que: cobre o fio do pot aberto, um curto ou o pot solto.
* Teste: com o motor parado, desconectar o fio do cursor do pot2 (A1). O esperado é ERR 1, e o motor não deve se mexer.
3. Motor travado
* O que muda: se o motor estiver girando e Azr não andar pelo menos 3° em T_TRAVA ms (valor inicial de 4000), chama entraFalha(2).
* Por que: cobre motor emperrado, eixo patinando e o pot desacoplado do eixo.
* Teste: segurar o rotor com a mão durante um movimento. O esperado é ERR 2 depois de uns 4 s.
4. Motor girando no sentido errado
* O que muda: se o motor for comandado num sentido e Azr andar mais de 5° no sentido oposto, chama entraFalha(3).
* Por que: cobre motor ou pot ligados invertidos. Nesse caso os limites de curso não seguram o rotor.
* Teste: inverter os fios do motor na ponte H e mandar um alvo próximo. O esperado é ERR 3 logo no início do movimento.
5. Margem antes do batente mecânico
* O que muda: separa dois limites. AZmin/AZmax continuam valendo para os comandos aceitos (±270°). Os novos AZcorteMin/AZcorteMax definem onde o motor é cortado e, por padrão, são iguais a ±270°, ajustáveis.
* Por que: permite cortar o motor alguns graus antes do batente para compensar a inércia, se o curso mecânico for justo.
* Teste: mandar 270:0 e -270:0 e medir quanto o rotor passa do ponto. Ajustar as constantes conforme o resultado.
6. Fim de curso físico (opcional, depende do hardware)
* O que muda: duas chaves de fim de curso ligadas em entradas digitais com INPUT_PULLUP (os pinos estão a definir). Uma chave acionada bloqueia o movimento naquele sentido e envia ERR 4.
* Alternativa sem firmware: chaves em série com o motor, com diodo para permitir o retorno.
* Teste: acionar cada chave com a mão durante o movimento.
7. Elevação (futuro)
* Quando houver pot e motor de elevação, repetir os passos 2 a 5 para a elevação.
Em cada passo, o VERSAO é atualizado, para que o comando V mostre qual correção está gravada na placa, e o cabeçalho do protocolo recebe os comandos ERR e RST.
