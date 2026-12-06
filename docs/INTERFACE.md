# Interface (Python) - ajustes planejados

Arquivos: SRC/PY/GPreader.py e SRC/PY/Teste_envia_recebe_serial. Base: tag v1.0-operacional.
Nesta etapa, a interface só recebe os ajustes necessários para acompanhar as mudanças do firmware (FIRMWARE.md). Regras gerais de trabalho: ver ROADMAP.md.


## 1. O que já está decidido e não deve ser alterado

- O GPreader atende o Gpredict com um subconjunto do protocolo rotctld (Hamlib): p, P az el, S, \dump_state e q. Há exatamente uma resposta por comando. Comando desconhecido recebe "RPRT -4", e P mal formado recebe "RPRT -8".
- Cada pacote TCP recebido é tratado como comando completo, com ou sem fim de linha, porque o Gpredict 2.2.1 no Windows não envia o fim de linha. Não voltar a exigir o fim de linha.
- A porta serial é aberta sem reiniciar o Arduino (dtr e rts desligados antes de abrir). Na partida, o GPreader pede V e ?.
- Os alvos vão ao Arduino terminados em fim de linha, no formato do rotor (-270 a 270).
- A resposta ao p usa a última linha POS, com o azimute convertido para 0-359. A elevação informada ao Gpredict é fixa em 30 (EL_FIXA).
- A lógica de rastreio (conversão de azimute, sentido da passagem, Dang) não muda nesta etapa.
- Python no máximo 3.13 e nenhuma dependência além do pyserial. O mesmo código deve rodar em Windows e Linux; só a porta serial muda.


## 2. Validação

Não fazer simulações para validar o código: nada de Arduino simulado nem de script imitando o Gpredict. A validação é feita pelo mantenedor, com o Arduino e o Gpredict reais.

Em cada mudança, revisar o código com atenção e entregar um roteiro curto de teste.


## 3. Ajustes, cada um depois do passo do firmware de que depende

### I1. Atualizar o script de teste da serial (depois de F1)

A versão no repositório está desatualizada:

- o arquivo não tem a extensão .py;
- envia sem fim de linha;
- lê uma linha depois de cada envio, de forma síncrona. Com o firmware atual, as linhas POS espontâneas chegam fora de ordem e parecem respostas trocadas;
- abre a porta reiniciando o Arduino.

Nova versão:

- Renomear para Teste_envia_recebe_serial.py pelo Git (git mv), para manter o histórico.
- Abrir a porta sem reiniciar o Arduino, como o GPreader, e pedir V e ? na partida.
- Ler a serial numa thread separada do teclado. Mostrar na hora as respostas, as linhas VER e as linhas ERR. Mostrar as linhas POS espontâneas no máximo uma a cada 5 s, sempre a mais recente.
- Enviar o que for digitado com fim de linha. O firmware já entende os comandos simplificados (N, SE, SD, S, R, ?, V e az:el), então o script não precisa traduzi-los.
- Digitar "sair" envia S ao Arduino, fecha a porta e encerra.
- Porta serial definida numa constante no início do arquivo, com o exemplo de Linux num comentário.
- O mantenedor tem uma versão testada em bancada (rev. 4) com a leitura em thread. Se ela for fornecida, partir dela.

Teste: rodar o script, enviar os comandos novos e conferir as respostas, com o rotor parado e girando.

### I2. GPreader: repassar o comando de parada do Gpredict (depois de F1)

- Hoje o comando S do Gpredict é respondido com "RPRT 0", mas não faz nada.
- Passa a enviar S ao Arduino e depois responder "RPRT 0".

Teste: com o rotor girando por um alvo do Gpredict, usar a parada no Gpredict e conferir que o rotor para.

### I3. GPreader: mostrar as falhas do Arduino (depois de F2)

- Reconhecer as linhas "ERR codigo" vindas do Arduino.
- Mostrá-las no console sempre, mesmo com DEBUG desligado, com o significado (1 = leitura do pot fora da faixa).
- Não enviar R automaticamente: limpar a falha é decisão do operador.
- O restante não muda: o GPreader continua respondendo ao Gpredict normalmente.

Teste: com o GPreader rodando, desconectar o fio do cursor do pot e conferir a mensagem no console.

### I4. GPreader: manter o indicador "PC" do visor aceso (depois de F4)

- O novo visor mostra o alerta "SEM PC" quando o Arduino passa 30 s sem receber comandos durante um rastreio.
- Hoje o GPreader só envia um alvo quando o azimute muda 2 graus ou mais, então podem passar mais de 30 s sem comando, por exemplo com o satélite baixo ou à espera do AOS. Isso daria um alarme falso.
- Solução: a cada comando p do Gpredict, enviar "?" ao Arduino antes de ler a posição. Isso também mantém atualizada a posição devolvida ao Gpredict.

Teste: rastrear uma passagem e conferir que o círculo do "PC" fica cheio e que o alerta "SEM PC" não aparece.
