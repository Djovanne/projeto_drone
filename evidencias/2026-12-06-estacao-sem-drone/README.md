# Estação com o app no celular e sem o drone, 06/12

Seis sessões da estação (`drone_system/`) entre 21h28 e 23h03, com o app (`android_app/`) num Galaxy Note 9 e sem a
aeronave. Nenhuma voou (a altura ficou em 0 o tempo todo). Vieram junto com o executável de 06/12, que usava as
configurações de `drone_system/config/` com `backend: dji_android`. Os arquivos ficam aqui com `git add -f`, porque
o `.gitignore` da raiz ignora CSV e JSONL.

| Sessão | O que a supervisão registrou | Causa |
|---|---|---|
| 21h28 (a primeira) | nenhuma falha | |
| 21h28, 21h39 e 22h38 | o app fechou a conexão, `SAFETY_COMM_LOST` | |
| 21h48 | 0,52 e 0,55 s sem telemetria, acima do watchdog de 0,5 s, `COMM_LOST` | economia de energia do Wi-Fi do celular. O app passou a segurar o Wi-Fi e a mandar a telemetria a 20 Hz (`android_app/LOG_IA.md`) |
| 22h38 | telemetria com 0,87 e 0,92 s de idade, `EMERGENCY_ABORT` com pouso no lugar, e o botão de emergência do operador (`operator_abort`) | o relógio do celular estava 0,73 s atrás do notebook. A estação passou a medir a idade pela hora de chegada no notebook (`drone_system/LOG_IA.md`) |
| 23h03 | bateria lida como 0%, `battery_critical`, abortado na decolagem | esperado, sem o drone o app não tem leitura de bateria |

Cada sessão tem `<missão>_<data>_<hora>_telemetry.csv`, uma linha por ciclo com estado, conexão, posição, velocidade,
comandos, alvo, distância estimada com a incerteza, tempo de permanência e violações, e
`<missão>_<data>_<hora>_events.jsonl`, um evento por linha.
