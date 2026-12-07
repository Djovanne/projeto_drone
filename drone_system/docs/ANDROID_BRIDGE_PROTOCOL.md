# Contrato do Protocolo TCP — Ponte PC ↔ Aplicativo Android (DJI Mini 4 Pro)

Este documento especifica exatamente o protocolo binário multiplexado implementado em `communication/protocol.py` e `communication/tcp_server.py`, para implementação sem divergência de bytes do cliente Kotlin (Android Studio + DJI Mobile SDK v5).

---

## 1. Topologia de Rede

- **PC (Python):** **Servidor TCP** escutando em `0.0.0.0:5000` (configurável em `config/system.yaml`). Ao iniciar, o servidor exibe no console/log todos os IPs IPv4 locais (ex.: IP do Hotspot Wi-Fi do Windows `192.168.137.1:5000`).
- **Celular Android (Kotlin + DJI MSDK v5):** **Cliente TCP** que abre uma **conexão TCP única persistente** para o IP e porta do PC, com `socket.tcpNoDelay = true`.
- **Unidades físicas:** Sistema Internacional (SI) — posições em `m`, velocidades em `m/s`, ângulos em `rad`, taxas angulares em `rad/s`, `timestamp` em segundos Unix (`Double` / `float64`, ex.: `System.currentTimeMillis() / 1000.0`).
- **Referencial local:** origem `(0, 0, 0)` no ponto inicial, `x` e `y` no plano do piso, `z` positivo para cima (altura do piso à face inferior da aeronave).

---

## 2. Enquadramento Binário (Cabeçalho Fixo de 9 Bytes)

Todo pacote trafegado no stream TCP (em ambas as direções) começa por um cabeçalho de **9 bytes em ordem Big-Endian** (equivalente a `struct "!2sBIH"` em Python):

| Offset (bytes) | Tamanho | Campo | Tipo | Valor / Regra |
| :---: | :---: | :--- | :--- | :--- |
| `0..1` | 2 bytes | `Magic` | ASCII `2s` | Constante fixa `0x44, 0x52` (`"DR"`) |
| `2` | 1 byte | `MsgType` | `uint8` (`B`) | `0x01=CMD`, `0x02=TEL`, `0x03=IMG`, `0x04=ACK_HB` |
| `3..6` | 4 bytes | `PayloadLen` | `uint32` (`I`) | Tamanho do payload em bytes (máximo `10.485.760` = 10 MiB) |
| `7..8` | 2 bytes | `Seq` | `uint16` (`H`) | Contador sequencial (`0..65535`, wrap-around) |
| `9..(9+N-1)` | `N` bytes | `Payload` | bytes | JSON UTF-8 (`CMD`/`TEL`/`ACK_HB`) ou Timestamp+JPEG (`IMG`) |

> **Atenção:** Se o cabeçalho não iniciar com `0x44 0x52` (`"DR"`) ou `PayloadLen > 10 MiB`, o servidor PC encerra a conexão com `ProtocolError` e aciona falha de comunicação.

---

## 3. Especificação das Mensagens por `MsgType`

### 3.1. `0x01` (`CMD`) — Comandos PC → Android (JSON UTF-8)

Todas as mensagens JSON incluem obrigatoriamente `"type"` (string) e `"timestamp"` (número Unix em segundos).

**Decolagem (`takeoff`):**
```json
{
  "type": "takeoff",
  "target_altitude_m": 1.8,
  "timestamp": 1733500001.250
}
```

**Velocidade contínua (`velocity` — traduzir para Virtual Stick no MSDK v5):**
```json
{
  "type": "velocity",
  "vx": 0.25,
  "vy": 0.0,
  "vz": 0.0,
  "yaw_rate": -0.15,
  "timestamp": 1733500002.100
}
```

**Parada imediata em voo pairado (`emergency_hover` — prioridade máxima):**
```json
{
  "type": "emergency_hover",
  "reason": "operator_emergency_button",
  "timestamp": 1733500005.410
}
```

**Pouso suave controlado (`land`):**
```json
{
  "type": "land",
  "max_vz_mps": 0.5,
  "timestamp": 1733500010.000
}
```

**Retorno controlado local (`return_to_home` — opcional, sem GNSS):**
```json
{
  "type": "return_to_home",
  "timestamp": 1733500008.750
}
```

---

### 3.2. `0x02` (`TEL`) — Telemetria Android → PC (JSON UTF-8, ≥ 10 Hz)

Enviar continuamente a **10–20 Hz** enquanto conectado. Todos os campos numéricos abaixo são obrigatórios:

```json
{
  "type": "telemetry",
  "x": 1.48,
  "y": 0.02,
  "z": 1.81,
  "vx": 0.03,
  "vy": -0.01,
  "vz": 0.0,
  "roll": 0.01,
  "pitch": -0.02,
  "yaw": 0.0,
  "battery_pct": 87.5,
  "flight_state": "HOVERING",
  "position_valid": true,
  "timestamp": 1733500002.150
}
```

Valores válidos para `flight_state`: `"IDLE"`, `"TAKING_OFF"`, `"FLYING"`, `"HOVERING"`, `"LANDING"`, `"LANDED"`, `"EMERGENCY"`.

---

### 3.3. `0x03` (`IMG`) — Frame de Câmera Android → PC (Binário: Timestamp + JPEG)

Para evitar o custo de CPU/banda de Base64, o payload de `0x03` é puramente binário:

| Offset no Payload | Tamanho | Campo | Formato |
| :---: | :---: | :--- | :--- |
| `0..7` | 8 bytes | `timestamp` | IEEE 754 `float64` (`Double`) **Big-Endian** (segundos Unix) |
| `8..(N-1)` | `N - 8` bytes | `jpeg_bytes` | Frame JPEG completo (`0xFF 0xD8 ... 0xFF 0xD9`), resolução sugerida `640×360` |

O PC decodifica `jpeg_bytes` diretamente com `cv2.imdecode(..., cv2.IMREAD_COLOR)`.

---

### 3.4. `0x04` (`ACK_HB`) — Confirmações e Heartbeats Bidirecionais (JSON UTF-8)

**Heartbeat enviado pelo PC a cada `0,2 s` (`heartbeat_interval_s`):**
```json
{
  "type": "heartbeat",
  "sender": "pc",
  "timestamp": 1733500002.200
}
```

**Confirmação (`ack`) enviada pelo Android após comandos críticos (`takeoff`, `emergency_hover`, `land`, `return_to_home`):**
```json
{
  "type": "ack",
  "command_type": "takeoff",
  "ok": true,
  "ref_seq": 14,
  "detail": "",
  "timestamp": 1733500001.280
}
```

---

## 4. Contrato de Watchdog e Failsafe (Obrigatório nos Dois Lados)

1. **Lado PC (`watchdog_timeout_s = 0.5 s`):** se o Android parar de enviar `TEL` (`0x02`) por mais de `0,5 s` ou o socket cair, o PC dispara `COMM_LOST → EMERGENCY_ABORT`, tenta enviar `emergency_hover` e bloqueia comandos de movimento.
2. **Lado Android (obrigatório implementar no Kotlin):** mantenha um timer do último pacote (`CMD` ou `heartbeat`) recebido do PC. Se passar mais de **`0,5 s`** sem receber nada do PC, **pare imediatamente o envio de Virtual Stick (velocidades zeradas = hover seguro)**.
3. **Perda do enlace de rádio do controle DJI:** configure o failsafe nativo do DJI Mini 4 Pro para **Hover** ou **Land** no lugar — **nunca RTH por GNSS** (ambiente interno, requisito R07).

---

## 5. Exemplo Mínimo de Referência em Kotlin (Android Studio)

```kotlin
import java.io.DataInputStream
import java.io.DataOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder

object DroneProtocol {
    const val MSG_CMD: Int = 0x01
    const val MSG_TEL: Int = 0x02
    const val MSG_IMG: Int = 0x03
    const val MSG_ACK_HB: Int = 0x04
    const val MAX_PAYLOAD_SIZE: Int = 10 * 1024 * 1024

    fun writePacket(out: DataOutputStream, msgType: Int, seq: Int, payload: ByteArray) {
        val header = ByteBuffer.allocate(9).order(ByteOrder.BIG_ENDIAN).apply {
            put('D'.code.toByte())
            put('R'.code.toByte())
            put(msgType.toByte())
            putInt(payload.size)
            putShort((seq and 0xFFFF).toShort())
        }.array()
        synchronized(out) {
            out.write(header)
            out.write(payload)
            out.flush()
        }
    }

    fun writeImagePacket(out: DataOutputStream, seq: Int, timestampSec: Double, jpegBytes: ByteArray) {
        val payload = ByteBuffer.allocate(8 + jpegBytes.size).order(ByteOrder.BIG_ENDIAN).apply {
            putDouble(timestampSec)
            put(jpegBytes)
        }.array()
        writePacket(out, MSG_IMG, seq, payload)
    }

    fun readPacket(input: DataInputStream): Triple<Int, Int, ByteArray> {
        val header = ByteArray(9)
        input.readFully(header)
        val buf = ByteBuffer.wrap(header).order(ByteOrder.BIG_ENDIAN)
        val m0 = buf.get()
        val m1 = buf.get()
        require(m0 == 'D'.code.toByte() && m1 == 'R'.code.toByte()) { "Magic inválido" }

        val msgType = buf.get().toInt() and 0xFF
        val payloadLen = buf.int
        val seq = buf.short.toInt() and 0xFFFF
        require(payloadLen in 0..MAX_PAYLOAD_SIZE) { "PayloadLen inválido: $payloadLen" }

        val payload = ByteArray(payloadLen)
        input.readFully(payload)
        return Triple(msgType, seq, payload)
    }
}
```
