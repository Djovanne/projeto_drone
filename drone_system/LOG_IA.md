# LOG_IA — Estação de Controle PC (`drone_system`)

Registro técnico das intervenções assistidas por IA na estação de controle Python (PSI3442 — DJI Mini 4 Pro).

---

## 2026-12-06 — Eliminação de falsos positivos dos watchdogs de 500 ms (`WATCHDOG 500 ms` e `telemetry_stale`)

### Diagnóstico observado em bancada (PC `192.168.43.95` ↔ Galaxy Note 9 `192.168.43.1`)
1. **Deriva de cadência do heartbeat PC → Android (~250 ms reais em vez de 200 ms):** em `communication/tcp_server.py`, `_monitor_loop` aguardava `0.05 s` por iteração e comparava `(now_mono - _last_heartbeat_sent_monotonic) >= 0.2`. Somada à granularidade de timer do Windows (~15,6 ms), a cadência efetiva era de ~248–253 ms, estourando o watchdog de 500 ms do Android sempre que havia uma única retransmissão ou pico de jitter no Wi-Fi 2,4 GHz.
2. **Dessincronismo de relógio (*clock skew*) entre Android e PC causando falso `telemetry_stale`:** medição via ADB mostrou o relógio do Galaxy Note 9 atrasado em **0,731 s** em relação ao PC (`PC - Phone = +0.731 s`). Como `SafetySupervisor.evaluate()` calcula `telemetry.age_s(time.time())`, pacotes recém-chegados já apareciam com idade > `0.50 s`, disparando `telemetry_stale` imediatamente ao iniciar a missão.
3. **Timeout agressivo de escrita TCP (`0.2 s`):** um pico pontual de latência no Wi-Fi durante `sendall()` podia derrubar o socket inteiro.

### Alterações realizadas
- **`communication/tcp_server.py` (`DroneTCPServer`):**
  - Agendamento de heartbeat em taxa fixa sem deriva (`_next_heartbeat_monotonic`, polling dinâmico de 5–20 ms), garantindo envio contínuo a **150 ms (~6,67 Hz)** em todos os estados (`INIT`, `TAKEOFF`, `HOLD`, etc.).
  - `socket.TCP_NODELAY = 1` habilitado no socket servidor e em cada socket cliente aceito, além de `SO_KEEPALIVE = 1` e tolerância a `socket.timeout` pontual em `_send_json` (encerra somente após 3 timeouts consecutivos ou erro real de socket).
  - `_recv_loop` atualizado para drenar todo o buffer já disponível no socket via `select.select(..., 0.0)` a cada ciclo de leitura, evitando acúmulo de amostras antigas de telemetria.
  - `_handle_packet` atualizado para registrar o instante de recepção local do PC (`time.time()`) na amostra `Telemetry` (eliminando falsos positivos de `telemetry_stale` por *clock skew*) e atualizar o timestamp de atividade imediatamente ao receber qualquer pacote válido `TEL` ou `ACK_HB` (`ack`/`heartbeat`) do Android.
- **`config/system.yaml` e `release/Estacao_Drone_PSI3442/config/system.yaml`:**
  - `network.heartbeat_interval_s` ajustado de `0.2` para `0.15`.
- **`tests/test_android_bridge_tcp.py`:**
  - Adicionado teste `test_telemetry_receipt_timestamp_handles_android_clock_skew` validando que telemetria com relógio 1,2 s atrasado no Android não gera falso `telemetry_stale`.
- **Release Windows:** `EstacaoDrone.exe` regerado via PyInstaller (`EstacaoDrone.spec`) e copiado para `release/Estacao_Drone_PSI3442/EstacaoDrone.exe`.
