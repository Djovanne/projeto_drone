package br.usp.poli.psi3442.djibridge.network

import android.content.Context
import android.net.wifi.WifiManager
import android.os.Build
import android.os.SystemClock
import android.util.Log
import br.usp.poli.psi3442.djibridge.dji.DjiDroneController
import br.usp.poli.psi3442.djibridge.protocol.DroneProtocol
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineExceptionHandler
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.selects.select
import org.json.JSONObject
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong

enum class TcpConnectionState {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    WATCHDOG_TIMEOUT,
    ERROR,
}

data class TcpUiState(
    val state: TcpConnectionState = TcpConnectionState.DISCONNECTED,
    val statusText: String = "Desconectado",
    val host: String = "",
    val port: Int = 5000,
    val watchdogTimeoutMs: Long = BridgeTcpClient.DEFAULT_WATCHDOG_TIMEOUT_MS,
    val txTelemetryCount: Long = 0L,
    val txFrameCount: Long = 0L,
    val rxCommandCount: Long = 0L,
    val watchdogTripped: Boolean = false,
)

/**
 * Cliente TCP persistente em Kotlin Coroutines para comunicação PC <-> Android:
 * - Leitura com `DataInputStream.readFully` (sem fragmentação de cabeçalho ou payload)
 * - Telemetria contínua a 20 Hz (`0x02 TEL`, 50 ms) com prioridade sobre frames de vídeo
 * - Envio de frames JPEG 640x360 da câmera (`0x03 IMG`) com fila de tamanho 1 (`latest-frame-only`)
 *   para o vídeo nunca bloquear telemetria ou ACKs
 * - `TCP_NODELAY = true` e `WifiManager.WifiLock` (`WIFI_MODE_FULL_LOW_LATENCY`) durante a sessão
 * - Watchdog local de 500 ms: se ficar > 0,5 s sem receber pacotes do PC ou se o socket cair,
 *   zera imediatamente o `VirtualStickManager` para hover seguro
 * - Blindado contra exceções em coroutines filhas e falhas de envio (nunca fecha o app subitamente).
 */
class BridgeTcpClient(
    context: Context,
    private val droneController: DjiDroneController,
    private val onEvent: (String) -> Unit = {},
) {
    private val appContext: Context = context.applicationContext

    private val exceptionHandler = CoroutineExceptionHandler { _, throwable ->
        if (throwable is CancellationException) return@CoroutineExceptionHandler
        val msg = throwable.message ?: throwable.javaClass.simpleName
        Log.e(TAG, "Exceção não propagada no escopo TCP (app protegido): $msg", throwable)
        logEvent("Erro interno de rede tratado com segurança: $msg")
    }

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO + exceptionHandler)

    private val _uiState = MutableStateFlow(TcpUiState())
    val uiState: StateFlow<TcpUiState> = _uiState.asStateFlow()

    private val seqCounter = AtomicInteger(0)
    private val lastPcPacketMs = AtomicLong(0L)
    private val watchdogActive = AtomicBoolean(false)
    private val activeWatchdogTimeoutMs = AtomicLong(DEFAULT_WATCHDOG_TIMEOUT_MS)

    private val txTelemetryCount = AtomicLong(0L)
    private val txFrameCount = AtomicLong(0L)
    private val rxCommandCount = AtomicLong(0L)

    private val wifiLockGuard = Any()
    private var wifiLock: WifiManager.WifiLock? = null

    @Volatile
    private var activeSocket: Socket? = null

    @Volatile
    private var connectionJob: Job? = null

    @Volatile
    private var ackChannel: Channel<JSONObject>? = null

    @Volatile
    private var telemetryChannel: Channel<JSONObject>? = null

    @Volatile
    private var frameChannel: Channel<Pair<Double, ByteArray>>? = null

    val isConnectedOrConnecting: Boolean
        get() = _uiState.value.state in setOf(
            TcpConnectionState.CONNECTING,
            TcpConnectionState.CONNECTED,
            TcpConnectionState.WATCHDOG_TIMEOUT,
        )

    fun connect(
        host: String,
        port: Int,
        watchdogTimeoutMs: Long = DEFAULT_WATCHDOG_TIMEOUT_MS,
    ) {
        disconnect(reason = "reconnect")

        val cleanHost = host.trim()
        val effectiveWatchdogMs = sanitizeWatchdogTimeoutMs(watchdogTimeoutMs)
        activeWatchdogTimeoutMs.set(effectiveWatchdogMs)

        if (cleanHost.isEmpty() || port !in 1..65535) {
            _uiState.value = TcpUiState(
                state = TcpConnectionState.ERROR,
                statusText = "IP ou porta inválidos ($cleanHost:$port)",
                host = cleanHost,
                port = port,
                watchdogTimeoutMs = effectiveWatchdogMs,
            )
            return
        }

        droneController.clearEmergencyLatch()
        txTelemetryCount.set(0L)
        txFrameCount.set(0L)
        rxCommandCount.set(0L)
        watchdogActive.set(false)

        _uiState.value = TcpUiState(
            state = TcpConnectionState.CONNECTING,
            statusText = "Conectando a $cleanHost:$port (WD ${effectiveWatchdogMs} ms)...",
            host = cleanHost,
            port = port,
            watchdogTimeoutMs = effectiveWatchdogMs,
        )
        logEvent("Conectando TCP em $cleanHost:$port (Watchdog=${effectiveWatchdogMs} ms)...")

        connectionJob = scope.launch {
            var socket: Socket? = null
            val localAckChannel = Channel<JSONObject>(
                capacity = ACK_QUEUE_CAPACITY,
                onBufferOverflow = BufferOverflow.DROP_OLDEST,
            )
            val localTelemetryChannel = Channel<JSONObject>(
                capacity = 1,
                onBufferOverflow = BufferOverflow.DROP_OLDEST,
            )
            // Fila de tamanho 1 (latest-frame-only): descarta frames antigos e nunca bloqueia telemetria/ACKs
            val localFrameChannel = Channel<Pair<Double, ByteArray>>(
                capacity = 1,
                onBufferOverflow = BufferOverflow.DROP_OLDEST,
            )
            ackChannel = localAckChannel
            telemetryChannel = localTelemetryChannel
            frameChannel = localFrameChannel

            try {
                acquireWifiLock()

                val tcpSocket = Socket()
                tcpSocket.tcpNoDelay = true
                tcpSocket.keepAlive = true
                tcpSocket.connect(InetSocketAddress(cleanHost, port), CONNECT_TIMEOUT_MS)
                tcpSocket.tcpNoDelay = true
                socket = tcpSocket
                activeSocket = tcpSocket

                val input = DataInputStream(BufferedInputStream(tcpSocket.getInputStream(), 65536))
                val output = DataOutputStream(BufferedOutputStream(tcpSocket.getOutputStream(), 65536))

                lastPcPacketMs.set(SystemClock.elapsedRealtime())
                watchdogActive.set(false)

                updateUiState(
                    state = TcpConnectionState.CONNECTED,
                    statusText = "Conectado ($cleanHost:$port | WD ${effectiveWatchdogMs} ms)",
                    host = cleanHost,
                    port = port,
                    watchdogTimeoutMs = effectiveWatchdogMs,
                )
                logEvent(
                    "TCP conectado em $cleanHost:$port (TCP_NODELAY=true, WifiLock ativo, Watchdog=${effectiveWatchdogMs} ms)."
                )

                droneController.onJpegFrame = { tsSec, jpegBytes ->
                    localFrameChannel.trySend(tsSec to jpegBytes)
                }

                // Ao detectar Pause/override físico no RC-N2, envia alerta imediato via ACK + telemetria
                droneController.onManualOverride = { overrideReason ->
                    enqueueAck(
                        targetChannel = localAckChannel,
                        commandType = "manual_override",
                        ok = false,
                        refSeq = 0,
                        detail = overrideReason,
                    )
                    runCatching {
                        val snap = droneController.currentTelemetry()
                        localTelemetryChannel.trySend(
                            DroneProtocol.buildTelemetryJson(
                                x = snap.x,
                                y = snap.y,
                                z = snap.z,
                                vx = snap.vx,
                                vy = snap.vy,
                                vz = snap.vz,
                                roll = snap.roll,
                                pitch = snap.pitch,
                                yaw = snap.yaw,
                                batteryPct = snap.batteryPct,
                                flightState = snap.flightState,
                                positionValid = snap.positionValid,
                                timestampSec = snap.timestamp,
                                manualOverride = snap.manualOverride,
                                manualOverrideReason = snap.manualOverrideReason,
                                virtualStickEnabled = snap.virtualStickEnabled,
                            ),
                        )
                    }
                }

                // 1) Produtor de telemetria a 20 Hz exatos (50 ms) — nunca bloqueado pelo vídeo
                val telemetryProducerJob = launch {
                    var nextDueMs = SystemClock.elapsedRealtime()
                    while (isActive) {
                        try {
                            val snap = droneController.currentTelemetry()
                            val json = DroneProtocol.buildTelemetryJson(
                                x = snap.x,
                                y = snap.y,
                                z = snap.z,
                                vx = snap.vx,
                                vy = snap.vy,
                                vz = snap.vz,
                                roll = snap.roll,
                                pitch = snap.pitch,
                                yaw = snap.yaw,
                                batteryPct = snap.batteryPct,
                                flightState = snap.flightState,
                                positionValid = snap.positionValid,
                                timestampSec = snap.timestamp,
                                manualOverride = snap.manualOverride,
                                manualOverrideReason = snap.manualOverrideReason,
                                virtualStickEnabled = snap.virtualStickEnabled,
                            )
                            localTelemetryChannel.trySend(json)
                        } catch (ce: CancellationException) {
                            throw ce
                        } catch (t: Throwable) {
                            Log.w(TAG, "Erro ao montar pacote de telemetria (ignorado)", t)
                        }
                        nextDueMs += TELEMETRY_PERIOD_MS
                        val nowMs = SystemClock.elapsedRealtime()
                        if (nextDueMs < nowMs) {
                            nextDueMs = nowMs + TELEMETRY_PERIOD_MS
                        }
                        delay((nextDueMs - nowMs).coerceAtLeast(1L))
                    }
                }

                // 2) Escritor único priorizado: ACK > Telemetria (20 Hz) > Último Frame JPEG (fila tamanho 1)
                //    Qualquer IOException no envio é capturada com segurança e encerra o socket sem crashar o app.
                val writerJob = launch {
                    try {
                        while (isActive) {
                            // Drena ACKs pendentes com prioridade máxima
                            val pendingAck = localAckChannel.tryReceive().getOrNull()
                            if (pendingAck != null) {
                                DroneProtocol.writeJsonPacket(
                                    out = output,
                                    msgType = DroneProtocol.MSG_ACK_HB,
                                    seq = nextSeq(),
                                    json = pendingAck,
                                )
                                continue
                            }

                            // Prioridade 2: telemetria mais recente
                            val pendingTel = localTelemetryChannel.tryReceive().getOrNull()
                            if (pendingTel != null) {
                                DroneProtocol.writeJsonPacket(
                                    out = output,
                                    msgType = DroneProtocol.MSG_TEL,
                                    seq = nextSeq(),
                                    json = pendingTel,
                                )
                                val count = txTelemetryCount.incrementAndGet()
                                refreshCounters(cleanHost, port)
                                if (count == 1L || count % 20L == 0L) {
                                    Log.d(TAG, "TX TEL=$count | TX IMG=${txFrameCount.get()} | RX CMD=${rxCommandCount.get()}")
                                }
                                continue
                            }

                            // Prioridade 3: frame JPEG mais recente (fila tamanho 1), se já disponível
                            val pendingFrame = localFrameChannel.tryReceive().getOrNull()
                            if (pendingFrame != null) {
                                DroneProtocol.writeImagePacket(
                                    out = output,
                                    seq = nextSeq(),
                                    timestampSec = pendingFrame.first,
                                    jpegBytes = pendingFrame.second,
                                )
                                txFrameCount.incrementAndGet()
                                refreshCounters(cleanHost, port)
                                continue
                            }

                            // Aguarda próximo item disponível mantendo ordem de prioridade ACK > TEL > IMG
                            select<Unit> {
                                localAckChannel.onReceive { ackJson ->
                                    DroneProtocol.writeJsonPacket(
                                        out = output,
                                        msgType = DroneProtocol.MSG_ACK_HB,
                                        seq = nextSeq(),
                                        json = ackJson,
                                    )
                                }
                                localTelemetryChannel.onReceive { telJson ->
                                    DroneProtocol.writeJsonPacket(
                                        out = output,
                                        msgType = DroneProtocol.MSG_TEL,
                                        seq = nextSeq(),
                                        json = telJson,
                                    )
                                    val count = txTelemetryCount.incrementAndGet()
                                    refreshCounters(cleanHost, port)
                                    if (count == 1L || count % 10L == 0L) {
                                        Log.d(TAG, "TX TEL=$count | TX IMG=${txFrameCount.get()} | RX CMD=${rxCommandCount.get()}")
                                    }
                                }
                                localFrameChannel.onReceive { (tsSec, jpegBytes) ->
                                    DroneProtocol.writeImagePacket(
                                        out = output,
                                        seq = nextSeq(),
                                        timestampSec = tsSec,
                                        jpegBytes = jpegBytes,
                                    )
                                    txFrameCount.incrementAndGet()
                                    refreshCounters(cleanHost, port)
                                }
                            }
                        }
                    } catch (ce: CancellationException) {
                        throw ce
                    } catch (t: Throwable) {
                        val msg = t.message ?: t.javaClass.simpleName
                        Log.w(TAG, "Falha controlada ao enviar pacote TCP (sem crash): $msg", t)
                        logEvent("Erro no envio TCP ($msg) — encerrando sessão e zerando VirtualStick.")
                        closeQuietly(tcpSocket)
                    }
                }

                // 3) Coroutine de watchdog local customizável (padrão 1000 ms, blindada contra exceções)
                val watchdogJob = launch {
                    while (isActive) {
                        try {
                            val elapsedMs = SystemClock.elapsedRealtime() - lastPcPacketMs.get()
                            if (elapsedMs > effectiveWatchdogMs) {
                                droneController.sendZeroVirtualStick("watchdog_${effectiveWatchdogMs}ms")
                                if (watchdogActive.compareAndSet(false, true)) {
                                    Log.w(
                                        WD_LOG_TAG,
                                        "[WD_TRIP] elapsed_ms=$elapsedMs threshold_ms=$effectiveWatchdogMs",
                                    )
                                    logEvent(
                                        "WATCHDOG ${effectiveWatchdogMs} ms DISPARADO (sem pacotes do PC há ${elapsedMs} ms) — VirtualStick zerado!"
                                    )
                                    updateUiState(
                                        state = TcpConnectionState.WATCHDOG_TIMEOUT,
                                        statusText = "WATCHDOG >${effectiveWatchdogMs}ms! Hover seguro ativo",
                                        host = cleanHost,
                                        port = port,
                                        watchdogTimeoutMs = effectiveWatchdogMs,
                                    )
                                }
                            }
                        } catch (ce: CancellationException) {
                            throw ce
                        } catch (t: Throwable) {
                            Log.w(TAG, "Erro interno no ciclo do watchdog (tratado)", t)
                        }
                        delay(WATCHDOG_CHECK_PERIOD_MS)
                    }
                }

                // 4) Loop principal de leitura bloqueante com DataInputStream.readFully
                try {
                    while (isActive) {
                        val packet = DroneProtocol.readPacket(input)
                        val nowMs = SystemClock.elapsedRealtime()
                        val prevMs = lastPcPacketMs.getAndSet(nowMs)
                        val dtMs = (nowMs - prevMs).coerceAtLeast(0L)
                        Log.i(
                            WD_LOG_TAG,
                            "[WD_RX] dt_ms=$dtMs threshold_ms=$effectiveWatchdogMs",
                        )
                        if (watchdogActive.compareAndSet(true, false)) {
                            logEvent("Comunicação com PC restabelecida; watchdog normalizado.")
                            updateUiState(
                                state = TcpConnectionState.CONNECTED,
                                statusText = "Conectado ($cleanHost:$port | WD ${effectiveWatchdogMs} ms)",
                                host = cleanHost,
                                port = port,
                                watchdogTimeoutMs = effectiveWatchdogMs,
                            )
                        }
                        handleIncomingPacketSafely(packet, localAckChannel, cleanHost, port)
                    }
                } finally {
                    telemetryProducerJob.cancel()
                    writerJob.cancel()
                    watchdogJob.cancel()
                }
            } catch (ce: CancellationException) {
                logEvent("Conexão TCP encerrada pelo usuário.")
                updateUiState(
                    state = TcpConnectionState.DISCONNECTED,
                    statusText = "Desconectado",
                    host = cleanHost,
                    port = port,
                )
            } catch (t: Throwable) {
                val msg = t.message ?: t.javaClass.simpleName
                Log.w(TAG, "Queda/erro na conexão TCP: $msg", t)
                logEvent("Socket TCP caiu: $msg — zerando VirtualStick.")
                updateUiState(
                    state = TcpConnectionState.ERROR,
                    statusText = "Desconectado (erro: $msg)",
                    host = cleanHost,
                    port = port,
                )
            } finally {
                // Failsafe obrigatório: ao perder o socket, zera imediatamente o VirtualStick e libera WifiLock
                droneController.onJpegFrame = null
                droneController.onManualOverride = null
                runCatching { droneController.sendZeroVirtualStick("tcp_disconnect_or_error") }
                localAckChannel.close()
                localTelemetryChannel.close()
                localFrameChannel.close()
                if (ackChannel === localAckChannel) ackChannel = null
                if (telemetryChannel === localTelemetryChannel) telemetryChannel = null
                if (frameChannel === localFrameChannel) frameChannel = null
                closeQuietly(socket)
                if (activeSocket === socket) {
                    activeSocket = null
                }
                releaseWifiLock()
            }
        }
    }

    private fun handleIncomingPacketSafely(
        packet: DroneProtocol.Packet,
        localAckChannel: Channel<JSONObject>,
        host: String,
        port: Int,
    ) {
        runCatching {
            handleIncomingPacket(packet, localAckChannel, host, port)
        }.onFailure { t ->
            val msg = t.message ?: t.javaClass.simpleName
            Log.w(TAG, "Pacote recebido inválido ou erro ao despachar comando (descartado sem queda): $msg", t)
            logEvent("Pacote PC descartado por erro de formato/execução: $msg")
        }
    }

    private fun handleIncomingPacket(
        packet: DroneProtocol.Packet,
        localAckChannel: Channel<JSONObject>,
        host: String,
        port: Int,
    ) {
        when (packet.msgType) {
            DroneProtocol.MSG_CMD -> {
                val json = DroneProtocol.decodeJsonPayload(packet.payload)
                val cmdType = json.optString("type", "")
                rxCommandCount.incrementAndGet()
                refreshCounters(host, port)

                when (cmdType) {
                    "takeoff" -> {
                        val targetAlt = json.optDouble("target_altitude_m", 1.80)
                        droneController.takeoff(targetAlt) { ok, detail ->
                            enqueueAck(localAckChannel, cmdType, ok, packet.seq, detail)
                        }
                    }

                    "velocity" -> {
                        val vx = json.optDouble("vx", 0.0)
                        val vy = json.optDouble("vy", 0.0)
                        val vz = json.optDouble("vz", 0.0)
                        val yawRate = json.optDouble("yaw_rate", 0.0)
                        droneController.sendVelocity(vx, vy, vz, yawRate)
                    }

                    "emergency_hover" -> {
                        val reason = json.optString("reason", "pc_emergency")
                        droneController.emergencyHover(reason) { ok, detail ->
                            enqueueAck(localAckChannel, cmdType, ok, packet.seq, detail)
                        }
                    }

                    "land" -> {
                        val maxVz = json.optDouble("max_vz_mps", 0.50)
                        droneController.land(maxVz) { ok, detail ->
                            enqueueAck(localAckChannel, cmdType, ok, packet.seq, detail)
                        }
                    }

                    "return_to_home" -> {
                        droneController.returnToHome { ok, detail ->
                            enqueueAck(localAckChannel, cmdType, ok, packet.seq, detail)
                        }
                    }

                    else -> {
                        logEvent("Comando desconhecido ignorado: '$cmdType' (seq=${packet.seq})")
                    }
                }
            }

            DroneProtocol.MSG_ACK_HB -> {
                val json: JSONObject = DroneProtocol.decodeJsonPayload(packet.payload)
                val kind = json.optString("type", "")
                if (kind == "heartbeat") {
                    Log.v(TAG, "Heartbeat recebido do PC (seq=${packet.seq}).")
                }
            }

            else -> {
                Log.w(TAG, "MsgType inesperado recebido do PC: 0x%02X".format(packet.msgType))
            }
        }
    }

    private fun enqueueAck(
        targetChannel: Channel<JSONObject>,
        commandType: String,
        ok: Boolean,
        refSeq: Int,
        detail: String,
    ) {
        runCatching {
            val ackJson = DroneProtocol.buildAckJson(
                commandType = commandType,
                ok = ok,
                refSeq = refSeq,
                detail = detail,
            )
            val result = targetChannel.trySend(ackJson)
            if (result.isFailure) {
                Log.w(TAG, "ACK para '$commandType' não enfileirado (canal fechado ou indisponível).")
            }
        }.onFailure {
            Log.w(TAG, "Falha controlada ao montar/enfileirar ACK para '$commandType'", it)
        }
    }

    fun disconnect(reason: String = "user_disconnect") {
        droneController.onJpegFrame = null
        droneController.onManualOverride = null
        runCatching { droneController.sendZeroVirtualStick(reason) }
        closeQuietly(activeSocket)
        activeSocket = null
        connectionJob?.cancel()
        connectionJob = null
        ackChannel?.close()
        ackChannel = null
        telemetryChannel?.close()
        telemetryChannel = null
        frameChannel?.close()
        frameChannel = null
        releaseWifiLock()
        val prev = _uiState.value
        _uiState.value = prev.copy(
            state = TcpConnectionState.DISCONNECTED,
            statusText = "Desconectado",
            watchdogTripped = false,
        )
    }

    fun triggerLocalEmergency() {
        runCatching {
            droneController.emergencyHover("local_android_emergency_button")
        }.onFailure {
            Log.e(TAG, "Erro ao acionar emergência local", it)
        }
        logEvent("BOTÃO DE EMERGÊNCIA LOCAL pressionado!")
    }

    fun shutdown() {
        disconnect("shutdown")
        scope.cancel()
    }

    @Suppress("DEPRECATION")
    private fun acquireWifiLock() {
        synchronized(wifiLockGuard) {
            runCatching {
                val existing = wifiLock
                if (existing != null && existing.isHeld) return

                val wifiManager = appContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
                if (wifiManager == null) {
                    Log.w(TAG, "WifiManager indisponível; prosseguindo sem WifiLock.")
                    return
                }
                val mode = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                    WifiManager.WIFI_MODE_FULL_LOW_LATENCY
                } else {
                    WifiManager.WIFI_MODE_FULL_HIGH_PERF
                }
                val lock = wifiManager.createWifiLock(mode, WIFI_LOCK_TAG).apply {
                    setReferenceCounted(false)
                    acquire()
                }
                wifiLock = lock
                Log.i(TAG, "WifiLock adquirido (mode=$mode).")
            }.onFailure {
                Log.w(TAG, "Não foi possível adquirir WifiLock (prosseguindo sem falha): ${it.message}", it)
            }
        }
    }

    private fun releaseWifiLock() {
        synchronized(wifiLockGuard) {
            runCatching {
                val lock = wifiLock
                wifiLock = null
                if (lock != null && lock.isHeld) {
                    lock.release()
                    Log.i(TAG, "WifiLock liberado.")
                }
            }.onFailure {
                Log.w(TAG, "Erro ao liberar WifiLock (ignorado): ${it.message}", it)
            }
        }
    }

    private fun nextSeq(): Int = seqCounter.incrementAndGet() and 0xFFFF

    private fun updateUiState(
        state: TcpConnectionState,
        statusText: String,
        host: String,
        port: Int,
        watchdogTimeoutMs: Long = activeWatchdogTimeoutMs.get(),
    ) {
        _uiState.value = TcpUiState(
            state = state,
            statusText = statusText,
            host = host,
            port = port,
            watchdogTimeoutMs = watchdogTimeoutMs,
            txTelemetryCount = txTelemetryCount.get(),
            txFrameCount = txFrameCount.get(),
            rxCommandCount = rxCommandCount.get(),
            watchdogTripped = watchdogActive.get(),
        )
    }

    private fun refreshCounters(host: String, port: Int) {
        val current = _uiState.value
        _uiState.value = current.copy(
            host = host,
            port = port,
            watchdogTimeoutMs = activeWatchdogTimeoutMs.get(),
            txTelemetryCount = txTelemetryCount.get(),
            txFrameCount = txFrameCount.get(),
            rxCommandCount = rxCommandCount.get(),
            watchdogTripped = watchdogActive.get(),
        )
    }

    private fun closeQuietly(socket: Socket?) {
        if (socket == null) return
        runCatching { socket.shutdownInput() }
        runCatching { socket.shutdownOutput() }
        runCatching { socket.close() }
    }

    private fun logEvent(message: String) {
        Log.i(TAG, message)
        runCatching { onEvent(message) }
    }

    companion object {
        private const val TAG = "BridgeTcpClient"
        const val WD_LOG_TAG = "PSI3442_WD"
        private const val WIFI_LOCK_TAG = "PSI3442:DjiBridgeLowLatencyWifiLock"
        private const val CONNECT_TIMEOUT_MS = 5_000
        private const val TELEMETRY_PERIOD_MS = 50L // 20 Hz
        private const val ACK_QUEUE_CAPACITY = 32
        const val DEFAULT_WATCHDOG_TIMEOUT_MS = 1000L // 1,0 s padrão configurável pela UI
        const val MIN_WATCHDOG_TIMEOUT_MS = 200L
        const val WATCHDOG_TIMEOUT_MS = DEFAULT_WATCHDOG_TIMEOUT_MS
        private const val WATCHDOG_CHECK_PERIOD_MS = 50L

        fun sanitizeWatchdogTimeoutMs(rawMs: Long?): Long =
            if (rawMs == null || rawMs < MIN_WATCHDOG_TIMEOUT_MS) {
                DEFAULT_WATCHDOG_TIMEOUT_MS
            } else {
                rawMs
            }
    }
}
