# LOG_IA — Aplicativo Ponte Android (`android_app` — `br.usp.poli.psi3442.djibridge`)

Registro técnico das intervenções assistidas por IA no aplicativo Android de ponte TCP / DJI Mobile SDK V5 (Galaxy Note 9 `SM-N9600`, Android 10 / API 29).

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
