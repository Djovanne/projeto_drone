# LOG_IA — Aplicativo Ponte Android (`android_app` — `br.usp.poli.psi3442.djibridge`)

Registro técnico das intervenções assistidas por IA no aplicativo Android de ponte TCP / DJI Mobile SDK V5 (Galaxy Note 9 `SM-N9600`, Android 10 / API 29).

- **IA / Plataforma utilizada:** Google Gemini / Google Antigravity (Google DeepMind)

---

## 2026-12-11 — Blindagem contra retomada após Pause/override no RC-N2, Watchdog customizável e logs `PSI3442_WD`

### Alterações realizadas
- **Trava de segurança `manualOverrideLatched` para botão Pause / sticks físicos / troca de modo no RC-N2:**
  - `dji/DjiDroneController.kt`: monitora simultaneamente `VirtualStickStateListener` (`onChangeReasonUpdate` para `RC_PAUSE_STOP`, `RC_SWITCH`, `RC_NOT_P_MODE`, `RC_ONE_KEY_GO_HOME`, `RC_LOST`, e `onVirtualStickStateUpdate` para queda de `isVirtualStickEnable` / autoridade `FlightControlAuthority.RC`) e `FlightControllerKey.KeyFlightMode`. Ao detectar pausa ou override físico:
    1. Zera os sticks e desabilita imediatamente o Virtual Stick (`setVirtualStickAdvancedModeEnabled(false)` + `disableVirtualStick(null)`);
    2. Ativa `manualOverrideLatched = true`, impedindo que qualquer comando `velocity`, `takeoff` ou `return_to_home` subsequente do PC reabilite o Virtual Stick sozinho;
    3. Registra no Log de Eventos da tela `[SEGURANÇA] Pausa/override físico no RC-N2 detectado — VirtualStick bloqueado até rearme` e dispara callback imediato para a ponte TCP.
  - `protocol/DroneProtocol.kt` e `network/BridgeTcpClient.kt`: inclusão dos campos `manual_override`, `manual_override_reason` e `virtual_stick_enabled` em todos os pacotes `TEL (0x02)` e envio imediato de `ACK` de alerta (`command_type="manual_override"`, `detail="rc_pause_pressed"`).
  - `MainActivity.kt` e `res/layout/activity_main.xml`: adicionado botão explícito **"Rearmar Controle"** (habilitado quando `manualOverrideLatched` está ativo) e diálogo de confirmação de segurança caso o operador inicie nova conexão enquanto travado.
- **Watchdog customizável na UI e telemetria estruturada no logcat:**
  - Adicionado campo numérico **Watchdog (ms)** (padrão `1000`, mínimo seguro `200 ms`, persistido em `SharedPreferences`) no card de conexão TCP.
  - Logs estruturados na tag `PSI3442_WD`: `[WD_RX] dt_ms=<valor> threshold_ms=<valor>` e `[WD_TRIP] elapsed_ms=<valor> threshold_ms=<valor>`.

---

## 2026-12-06 — Estabilização Wi-Fi / 20 Hz TEL / Fila `latest-frame-only` e blindagem contra crashes

### Diagnóstico observado em bancada
1. **Economia de energia Wi-Fi no Android:** sem `WifiManager.WifiLock` (`WIFI_MODE_FULL_LOW_LATENCY`), picos de 107–143 ms e perda pontual no Wi-Fi 2,4 GHz geravam disparos do watchdog local de 500 ms.
2. **Margem estreita de telemetria (`10 Hz` / `100 ms`) e disputa de saída com vídeo JPEG:** `telemetryJob` e `imageJob` competiam pelo mesmo stream de saída.
3. **Risco de fechamento súbito (crash) em falhas de envio ou callbacks do SDK:**
   - `telemetryJob` e `imageJob` rodavam em `launch` filhos sem `try/catch` e sem `CoroutineExceptionHandler` no `scope`; uma `IOException` (`Broken pipe` / `Connection reset`) no envio encerrava o processo.
   - `SimpleDateFormat` em `MainActivity.appendLog()` era chamado fora da UI thread (não é *thread-safe*).
   - `startKeyListeners()`, `takeoff()`, `land()` e callbacks do DJI MSDK V5 em `DjiDroneController.kt` não tinham isolamento completo com `runCatching`.

### Alterações realizadas
- **`app/src/main/AndroidManifest.xml`:**
  - Adicionada permissão `android.permission.WAKE_LOCK` (exigida para adquirir `WifiLock`).
- **`app/src/main/java/br/usp/poli/psi3442/djibridge/network/BridgeTcpClient.kt`:**
  - Taxa de envio de telemetria `TEL (0x02)` elevada de **10 Hz (100 ms)** para **20 Hz (50 ms)** com agendamento em taxa fixa, ampliando a margem de segurança do monitor `telemetry_stale` (500 ms) no PC.
  - `tcpSocket.tcpNoDelay = true` e `tcpSocket.keepAlive = true` habilitados na conexão TCP.
  - Aquisição de `WifiManager.WifiLock` (`WIFI_MODE_FULL_LOW_LATENCY` em API >= 29; `WIFI_MODE_FULL_HIGH_PERF` em APIs anteriores) ao conectar e liberação garantida em `finally` e `disconnect()`.
  - Escritor único priorizado (**ACK → Telemetria 20 Hz → Vídeo**) com fila de tamanho 1 (`capacity = 1, BufferOverflow.DROP_OLDEST`, *latest-frame-only*) para frames JPEG, evitando que vídeo bloqueie telemetria/ACKs.
  - Blindagem completa com `CoroutineExceptionHandler` e `try/catch` em todas as coroutines de rede e no dispatch de pacotes recebidos.
- **`app/src/main/java/br/usp/poli/psi3442/djibridge/dji/DjiDroneController.kt`:**
  - Proteção `runCatching` em `startKeyListeners()`, `takeoff()`, `land()`, `emergencyHover()`, `returnToHome()` e callbacks do DJI SDK; reciclagem garantida de `Bitmap` no `finally`; `sendZeroVirtualStick()` condicionado a `_isDroneConnected.value`.
- **`app/src/main/java/br/usp/poli/psi3442/djibridge/MainActivity.kt`:**
  - Formatação de `SimpleDateFormat` movida para dentro de `runOnUiThread` com checagem `isDestroyed/isFinishing`.
  - Suporte opcional a extras de `Intent` (`extra_pc_ip`, `extra_pc_port`, `extra_auto_connect`) para testes automatizados via ADB.
