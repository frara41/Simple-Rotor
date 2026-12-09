# Roadmap - Simple-Rotor (PT2ATC-RTR)

Base: tag v1.0-operacional (03/12/2026), versão testada no rotor.

Este arquivo diz o que fazer agora e como trabalhar. Os detalhes estão em:

- docs/FIRMWARE.md - mudanças no Arduino (SRC/INO/PT2ATC_RTR/PT2ATC_RTR.ino)
- docs/INTERFACE.md - ajustes no Python (SRC/PY), só para acompanhar o firmware


## Regras para o Claude Code

1. Ler este arquivo e o documento da parte a alterar antes de propor qualquer mudança.
2. Uma mudança por vez. Propor, esperar o OK do mantenedor, aplicar. Só então passar à próxima.
3. Um commit por mudança aprovada, com mensagem em português citando o item (ex.: "F2 - proteção da leitura do pot").
4. Explicar cada mudança de forma didática: o que muda, por quê e qual trecho do código original foi substituído. O mantenedor está aprendendo programação e Git.
5. Não fazer simulações para validar o código (nada de Arduino simulado, stubs, modelos do rotor ou imitação do Gpredict). A validação é feita pelo mantenedor, na bancada e no rotor. Em cada mudança, entregar um roteiro curto de teste para ele executar. Única exceção: a renderização das telas do visor OLED (FIRMWARE.md, passo F4).
6. Não mudar nomes de arquivos nem pastas. O histórico fica no Git, não em nomes como "_v2".
7. Repositório público: nada de dados pessoais, senhas, nomes de máquinas ou portas específicas.
8. Ambiente de teste: Windows 8.1. Python no máximo 3.13, sem dependências novas (hoje só pyserial). Firmware compilado e gravado com a Arduino IDE 2.1.1, sem bibliotecas novas.


## Próximos passos

Firmware (detalhes em FIRMWARE.md), nesta ordem:

- F1. Comandos simplificados e comando de parada
- F2. Proteções: estado de falha, leitura do pot fora da faixa e limites de curso
- F3. Correção do apontamento: parar quando o rotor passar do alvo
- F4. Novo visor OLED (simplificado no F4.1; economia de RAM no F4.2)
- D1. Diagnóstico: PWM do motor no visor, para investigar os travamentos do rotor em operação

Interface (detalhes em INTERFACE.md), cada item depois do passo do firmware de que depende:

- I1. Atualizar o script de teste da serial (depois de F1)
- I2. GPreader: repassar o comando de parada do Gpredict (depois de F1)
- I3. GPreader: mostrar as mensagens de falha do Arduino (depois de F2)
- I4. GPreader: manter o indicador "PC" do visor aceso (depois de F4). Opcional desde o F4.1: o alerta "SEM PC" foi removido; sem o I4, só o círculo do PC fica vazio nos intervalos longos sem comandos.

Depois desses passos: o usuário vai realizar testes com passagens reais. O que vem a seguir será decidido com base nos resultados.


## Pendências de bancada (fora do código)

- Trocar o capacitor cerâmico no A1 por um eletrolítico de 4,7 a 10 uF (+ no A1, - no GND). Reduz o ruído da leitura do pot, o que ajuda a nova regra de parada (F3).
- Medir quanto o rotor passa de +-270 graus por inércia, para ajustar a margem de corte (F2).
