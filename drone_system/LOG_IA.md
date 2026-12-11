# LOG_IA — Estação de Controle PC (`drone_system`)

Registro técnico das intervenções assistidas por IA na estação de controle Python (PSI3442 — DJI Mini 4 Pro).

- **IA / Plataforma utilizada:** Google Gemini / Google Antigravity (Google DeepMind)

---

## 2026-12-11 — Trava de segurança para Pause/override físico no RC-N2, watchdog 1,0 s / heartbeat 500 ms e pacote de release

### Alterações realizadas
- **Segurança contra retomada após botão Pause / troca de modo no controle RC-N2:**
  - `core/models.py`: adicionado `FailureReason.MANUAL_OVERRIDE` e campos opcionais `manual_override`, `manual_override_reason` e `virtual_stick_enabled` em `Telemetry`.
  - `communication/protocol.py` e `communication/tcp_server.py`: suporte completo à desserialização e detecção imediata (via pacote `TEL` ou alerta `ACK` com `command_type="manual_override"` / `rc_pause_pressed`) acionando callback `on_manual_override`.
  - `drone/android_bridge/android_bridge_adapter.py`: trava `_manual_override_latched` que bloqueia `takeoff`, `send_velocity_command` e `return_to_home` enquanto o override físico estiver ativo.
  - `safety/safety_supervisor.py` e `core/mission_manager.py`: ao detectar `manual_override=True` ou queda inesperada de `virtual_stick_enabled` (`True -> False`) durante voo ativo, dispara imediatamente `CRITICAL_FAILURE -> EMERGENCY_ABORT` (`auto_land=False`, sem enviar novos comandos de movimento nem disputar controle com o piloto humano) até reset explícito da missão e rearme no app Android.
- **Ajuste de tempos de watchdog/heartbeat e instrumentação de link:**
  - `config/system.yaml` e `release/Estacao_Drone_PSI3442/config/system.yaml`: `network.heartbeat_interval_s: 0.50` (2 Hz em repouso) e `network.watchdog_timeout_s: 1.0`.
  - `communication/tcp_server.py`: instrumentação leve de temporização (`tx_cmd_ts`, `dt_tx_ms`, `rx_tel_ts`, `dt_rx_ms`, `rtt_est_ms`) com buffer circular e callback `on_link_metric`.
  - `scripts/test_20min_link.py`: teste CLI de estabilidade de 20 minutos combinando métricas do servidor Python com captura em tempo real de `PSI3442_WD` via ADB logcat em CSV + resumo estatístico (média, p95, máx e total de disparos do watchdog).
- **Testes automatizados:** adicionados testes unitários e de integração TCP para instrumentação de link, `manual_override` e perda de `virtual_stick_enabled` em `tests/test_safety_supervisor.py` e `tests/test_android_bridge_tcp.py`.
- **Release final:** regerado `EstacaoDrone.exe` (PyInstaller) e empacotado em `release_github/EstacaoDrone-Windows-Release.zip`.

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
