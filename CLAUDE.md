# Simple-Rotor (PT2ATC-RTR)

Controlador de rotor de antenas para rastreio de satélites de radioamador.

- SRC/INO/PT2ATC_RTR/PT2ATC_RTR.ino: firmware do Arduino (só azimute nesta versão)
- SRC/INO/RotorPotCall/RotorPotCall.ino: calibração do potenciômetro
- SRC/PY/GPreader.py: ponte entre o Gpredict (protocolo rotctld) e o Arduino (serial)
- SRC/PY/Teste_envia_recebe_serial: teste manual da serial

Antes de propor ou alterar qualquer código, leia docs/ROADMAP.md e o documento da parte a alterar (docs/FIRMWARE.md ou docs/INTERFACE.md), e siga as regras do roadmap. As principais:

- Responder e escrever commits em português.
- Uma mudança por vez, só depois do OK do mantenedor, com um commit por mudança.
- Explicar cada mudança de forma didática, dizendo qual trecho do código original foi substituído.
- Não fazer simulações para validar o código, exceto a renderização das telas do OLED. Entregar um roteiro de teste de bancada.
- Não alterar o protocolo serial, o protocolo com o Gpredict, pinos ou valores de calibração sem aprovação.
- Python no máximo 3.13, só pyserial. Firmware compilado e gravado com a Arduino IDE 2.1.1 (ambiente de teste, Windows 8.1), sem bibliotecas novas.
- Repositório público: nada de dados pessoais, senhas, nomes de máquinas ou portas específicas.
