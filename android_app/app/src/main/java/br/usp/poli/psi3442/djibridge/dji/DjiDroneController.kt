package br.usp.poli.psi3442.djibridge.dji

import android.content.Context
import android.graphics.Bitmap
import android.os.SystemClock
import android.util.Log
import br.usp.poli.psi3442.djibridge.protocol.DroneProtocol
import dji.open.pilot.client.manager.ServerState
import dji.sdk.keyvalue.key.BatteryKey
import dji.sdk.keyvalue.key.FlightControllerKey
import dji.sdk.keyvalue.key.KeyTools
import dji.sdk.keyvalue.value.common.Attitude
import dji.sdk.keyvalue.value.common.ComponentIndexType
import dji.sdk.keyvalue.value.common.EmptyMsg
import dji.sdk.keyvalue.value.common.Velocity3D
import dji.sdk.keyvalue.value.flightcontroller.FlightControlAuthority
import dji.sdk.keyvalue.value.flightcontroller.FlightCoordinateSystem
import dji.sdk.keyvalue.value.flightcontroller.FlightControlAuthorityChangeReason
import dji.sdk.keyvalue.value.flightcontroller.FlightMode
import dji.sdk.keyvalue.value.flightcontroller.RollPitchControlMode
import dji.sdk.keyvalue.value.flightcontroller.VerticalControlMode
import dji.sdk.keyvalue.value.flightcontroller.VirtualStickFlightControlParam
import dji.sdk.keyvalue.value.flightcontroller.YawControlMode
import dji.v5.common.callback.CommonCallbacks
import dji.v5.common.error.IDJIError
import dji.v5.common.register.DJISDKInitEvent
import dji.v5.manager.KeyManager
import dji.v5.manager.SDKManager
import dji.v5.manager.aircraft.virtualstick.VirtualStickManager
import dji.v5.manager.aircraft.virtualstick.VirtualStickState
import dji.v5.manager.aircraft.virtualstick.VirtualStickStateListener
import dji.v5.manager.datacenter.MediaDataCenter
import dji.v5.manager.interfaces.ICameraStreamManager
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.io.ByteArrayOutputStream
import java.nio.ByteBuffer
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import kotlin.math.hypot

data class TelemetrySnapshot(
    val x: Double = 0.0,
    val y: Double = 0.0,
    val z: Double = 0.0,
    val vx: Double = 0.0,
    val vy: Double = 0.0,
    val vz: Double = 0.0,
    val roll: Double = 0.0,
    val pitch: Double = 0.0,
    val yaw: Double = 0.0,
    val batteryPct: Double = 0.0,
    val flightState: String = "IDLE",
    val positionValid: Boolean = false,
    val manualOverride: Boolean = false,
    val manualOverrideReason: String = "",
    val virtualStickEnabled: Boolean = false,
    val timestamp: Double = DroneProtocol.nowUnixSeconds(),
)

/**
 * Controlador de integração com o DJI Mobile SDK V5:
 * - Inicialização e registro do SDK (`SDKManager`)
 * - Assinatura de telemetria (`FlightControllerKey`, `BatteryKey`)
 * - Captura e codificação JPEG 640x360 da câmera (`CameraStreamManager`)
 * - Atuação via `VirtualStickManager` (Advanced Mode) + ações de decolagem/pouso/emergência
 */
class DjiDroneController(
    private val onEvent: (String) -> Unit = {},
) {
    private val stateLock = Any()

    private val _sdkStatus = MutableStateFlow("Não inicializado")
    val sdkStatus: StateFlow<String> = _sdkStatus.asStateFlow()

    private val _isSdkRegistered = MutableStateFlow(false)
    val isSdkRegistered: StateFlow<Boolean> = _isSdkRegistered.asStateFlow()

    private val _isDroneConnected = MutableStateFlow(false)
    val isDroneConnected: StateFlow<Boolean> = _isDroneConnected.asStateFlow()

    private val _cameraActive = MutableStateFlow(false)
    val cameraActive: StateFlow<Boolean> = _cameraActive.asStateFlow()

    private val _virtualStickActive = MutableStateFlow(false)
    val virtualStickActive: StateFlow<Boolean> = _virtualStickActive.asStateFlow()

    private val _manualOverrideLatched = MutableStateFlow(false)
    val manualOverrideLatched: StateFlow<Boolean> = _manualOverrideLatched.asStateFlow()

    private val _telemetry = MutableStateFlow(TelemetrySnapshot())
    val telemetry: StateFlow<TelemetrySnapshot> = _telemetry.asStateFlow()

    @Volatile
    var onJpegFrame: ((timestampSec: Double, jpegBytes: ByteArray) -> Unit)? = null

    @Volatile
    var onManualOverride: ((reason: String) -> Unit)? = null

    private val isInitialized = AtomicBoolean(false)
    private val isVirtualStickEnabling = AtomicBoolean(false)
    private val isEncodingFrame = AtomicBoolean(false)
    private val lastFrameSentMs = AtomicLong(0L)

    // Estado interno protegido por stateLock
    private var localX = 0.0
    private var localY = 0.0
    private var altitudeZ = 0.0
    private var velX = 0.0
    private var velY = 0.0
    private var velZ = 0.0
    private var rollRad = 0.0
    private var pitchRad = 0.0
    private var yawRad = 0.0
    private var batteryPct = 0.0
    private var isFlying = false
    private var areMotorsOn = false
    private var flightMode: FlightMode = FlightMode.UNKNOWN
    private var hasVelocityUpdate = false
    private var hasAltitudeUpdate = false
    private var lastVelocityTimestampMs = 0L
    private var emergencyLatched = false
    private var manualOverrideLatchedInternal = false
    private var manualOverrideReason = ""
    private var virtualStickDisableRequestedByApp = false
    private var lastWasFlying = false

    private var activeCameraIndex: ComponentIndexType? = null
    private var cameraListenerRegistered = false

    private val virtualStickListener = object : VirtualStickStateListener {
        override fun onVirtualStickStateUpdate(stickState: VirtualStickState) {
            runCatching {
                val wasEnabled = _virtualStickActive.value
                val enabled = stickState.isVirtualStickEnable
                val owner = stickState.currentFlightControlAuthorityOwner
                _virtualStickActive.value = enabled

                val requestedByApp = synchronized(stateLock) { virtualStickDisableRequestedByApp }

                // Se o VirtualStick estava ativo e caiu sem solicitação do app (ex.: botão Pause ou sticks físicos no RC-N2)
                if (wasEnabled && !enabled && !requestedByApp) {
                    val ownerName = owner?.name ?: "UNKNOWN"
                    triggerManualOverride(
                        reasonTag = "rc_pause_pressed",
                        detail = "virtual_stick_disabled_owner_$ownerName",
                    )
                    return@runCatching
                }

                // Se a autoridade voltou para o RC físico enquanto o VirtualStick estava sinalizado
                if (enabled && owner == FlightControlAuthority.RC) {
                    triggerManualOverride(
                        reasonTag = "rc_manual_stick",
                        detail = "authority_owner_RC",
                    )
                    return@runCatching
                }

                if (enabled && !stickState.isVirtualStickAdvancedModeEnabled && !_manualOverrideLatched.value) {
                    VirtualStickManager.getInstance().setVirtualStickAdvancedModeEnabled(true)
                }
                publishTelemetrySnapshot()
            }.onFailure {
                Log.w(TAG, "Erro em onVirtualStickStateUpdate (tratado)", it)
            }
        }

        override fun onChangeReasonUpdate(reason: FlightControlAuthorityChangeReason) {
            runCatching {
                logEvent("VirtualStick autoridade alterada: $reason")
                val mappedOverrideReason = when (reason) {
                    FlightControlAuthorityChangeReason.RC_PAUSE_STOP -> "rc_pause_pressed"
                    FlightControlAuthorityChangeReason.RC_SWITCH -> "rc_mode_switch"
                    FlightControlAuthorityChangeReason.RC_NOT_P_MODE -> "rc_not_p_mode"
                    FlightControlAuthorityChangeReason.RC_ONE_KEY_GO_HOME -> "rc_go_home_pressed"
                    FlightControlAuthorityChangeReason.RC_LOST -> "rc_lost"
                    FlightControlAuthorityChangeReason.BATTERY_LOW_GO_HOME,
                    FlightControlAuthorityChangeReason.BATTERY_SUPER_LOW_LANDING,
                    -> "aircraft_safety_override"
                    else -> null
                }
                if (mappedOverrideReason != null) {
                    triggerManualOverride(
                        reasonTag = mappedOverrideReason,
                        detail = reason.name,
                    )
                }
            }.onFailure {
                Log.w(TAG, "Erro em onChangeReasonUpdate (tratado)", it)
            }
        }
    }

    private val availableCameraListener =
        object : ICameraStreamManager.AvailableCameraUpdatedListener {
            override fun onAvailableCameraUpdated(availableCameraList: MutableList<ComponentIndexType>) {
                runCatching {
                    val preferred = when {
                        availableCameraList.contains(ComponentIndexType.LEFT_OR_MAIN) -> ComponentIndexType.LEFT_OR_MAIN
                        availableCameraList.isNotEmpty() -> availableCameraList.first()
                        else -> null
                    }
                    if (preferred != null) {
                        attachCameraFrameListener(preferred)
                    } else {
                        detachCameraFrameListener()
                    }
                }.onFailure {
                    Log.w(TAG, "Erro em onAvailableCameraUpdated (tratado)", it)
                }
            }

            override fun onCameraStreamEnableUpdate(
                cameraStreamEnableMap: MutableMap<ComponentIndexType, Boolean>,
            ) {
                runCatching {
                    val enabledCamera = cameraStreamEnableMap.entries.firstOrNull { it.value }?.key
                    if (enabledCamera != null && !cameraListenerRegistered) {
                        attachCameraFrameListener(enabledCamera)
                    } else if (enabledCamera == null && cameraListenerRegistered) {
                        _cameraActive.value = false
                    }
                }.onFailure {
                    Log.w(TAG, "Erro em onCameraStreamEnableUpdate (tratado)", it)
                }
            }
        }

    private val cameraFrameListener =
        ICameraStreamManager.CameraFrameListener { frameData, offset, length, width, height, format ->
            val callback = onJpegFrame ?: return@CameraFrameListener
            if (width <= 0 || height <= 0 || length <= 0) return@CameraFrameListener

            val nowMs = SystemClock.elapsedRealtime()
            if (nowMs - lastFrameSentMs.get() < MIN_FRAME_INTERVAL_MS) {
                return@CameraFrameListener
            }
            if (!isEncodingFrame.compareAndSet(false, true)) {
                return@CameraFrameListener
            }

            var sourceBitmap: Bitmap? = null
            var targetBitmap: Bitmap? = null
            try {
                if (format != ICameraStreamManager.FrameFormat.RGBA_8888) {
                    return@CameraFrameListener
                }
                val expectedBytesLong = width.toLong() * height.toLong() * 4L
                if (expectedBytesLong <= 0L || expectedBytesLong > Int.MAX_VALUE) {
                    return@CameraFrameListener
                }
                val expectedBytes = expectedBytesLong.toInt()
                if (length < expectedBytes || offset < 0 || offset + expectedBytes > frameData.size) {
                    return@CameraFrameListener
                }

                sourceBitmap = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888)
                sourceBitmap.copyPixelsFromBuffer(ByteBuffer.wrap(frameData, offset, expectedBytes))

                targetBitmap = if (width == TARGET_WIDTH && height == TARGET_HEIGHT) {
                    sourceBitmap
                } else {
                    Bitmap.createScaledBitmap(sourceBitmap, TARGET_WIDTH, TARGET_HEIGHT, true).also {
                        sourceBitmap.recycle()
                        sourceBitmap = null
                    }
                }

                val baos = ByteArrayOutputStream(32 * 1024)
                val compressed = targetBitmap.compress(Bitmap.CompressFormat.JPEG, JPEG_QUALITY, baos)

                if (compressed) {
                    lastFrameSentMs.set(nowMs)
                    callback(DroneProtocol.nowUnixSeconds(), baos.toByteArray())
                }
            } catch (t: Throwable) {
                Log.w(TAG, "Erro ao converter frame da câmera para JPEG 640x360", t)
            } finally {
                runCatching {
                    if (targetBitmap != null && !targetBitmap.isRecycled) {
                        targetBitmap.recycle()
                    }
                    if (sourceBitmap != null && sourceBitmap !== targetBitmap && !sourceBitmap.isRecycled) {
                        sourceBitmap.recycle()
                    }
                }
                isEncodingFrame.set(false)
            }
        }

    fun initSdk(context: Context) {
        if (!isInitialized.compareAndSet(false, true)) return

        _sdkStatus.value = "Inicializando SDK..."
        logEvent("Iniciando DJI Mobile SDK V5...")

        val callback = object : dji.v5.manager.interfaces.SDKManagerCallback {
            override fun onRegisterSuccess() {
                runCatching {
                    _isSdkRegistered.value = true
                    _sdkStatus.value = "Registrado"
                    logEvent("DJI SDK registrado com sucesso.")
                    startVirtualStickMonitoring()
                    startCameraDiscovery()
                    startKeyListeners()
                }.onFailure {
                    Log.e(TAG, "Erro em onRegisterSuccess (tratado)", it)
                }
            }

            override fun onRegisterFailure(error: IDJIError) {
                runCatching {
                    _isSdkRegistered.value = false
                    val msg = error.description() ?: error.errorCode()
                    _sdkStatus.value = "Falha no registro: $msg"
                    logEvent("Falha no registro do DJI SDK: $msg")
                }.onFailure {
                    Log.e(TAG, "Erro em onRegisterFailure (tratado)", it)
                }
            }

            override fun onProductDisconnect(productId: Int) {
                runCatching {
                    _isDroneConnected.value = false
                    _cameraActive.value = false
                    _virtualStickActive.value = false
                    logEvent("Drone desconectado (productId=$productId).")
                    synchronized(stateLock) {
                        hasVelocityUpdate = false
                        hasAltitudeUpdate = false
                        isFlying = false
                        areMotorsOn = false
                    }
                    publishTelemetrySnapshot()
                }.onFailure {
                    Log.e(TAG, "Erro em onProductDisconnect (tratado)", it)
                }
            }

            override fun onProductConnect(productId: Int) {
                runCatching {
                    _isDroneConnected.value = true
                    logEvent("Drone conectado (productId=$productId).")
                    resetLocalOrigin()
                    startKeyListeners()
                    startCameraDiscovery()
                    publishTelemetrySnapshot()
                }.onFailure {
                    Log.e(TAG, "Erro em onProductConnect (tratado)", it)
                }
            }

            override fun onProductChanged(productId: Int) {
                logEvent("Produto DJI alterado (productId=$productId).")
            }

            override fun onInitProcess(event: DJISDKInitEvent, totalProcess: Int) {
                _sdkStatus.value = "Init: ${event.name} ($totalProcess%)"
                if (event == DJISDKInitEvent.INITIALIZE_COMPLETE) {
                    runCatching { SDKManager.getInstance().registerApp() }
                        .onFailure {
                            _sdkStatus.value = "Erro registerApp: ${it.message}"
                            logEvent("Exceção ao chamar registerApp(): ${it.message}")
                        }
                }
            }

            @Deprecated("Deprecated in DJI MSDK V5")
            override fun onDatabaseDownloadProgress(current: Long, total: Long) {
                // Não utilizado em voo interno
            }

            override fun onRemoteServerStateUpdated(serverState: ServerState) {
                Log.d(TAG, "RemoteServerState atualizado: $serverState")
            }

            override fun onRemoteServerCompatibleError(error: IDJIError) {
                Log.w(TAG, "RemoteServerCompatibleError: ${error.description()}")
            }
        }

        runCatching {
            SDKManager.getInstance().init(context.applicationContext, callback)
        }.onFailure { t ->
            isInitialized.set(false)
            _sdkStatus.value = "Erro na inicialização: ${t.message}"
            logEvent("Erro ao inicializar DJI SDK: ${t.message}")
        }
    }

    private fun startVirtualStickMonitoring() {
        runCatching {
            VirtualStickManager.getInstance().setVirtualStickStateListener(virtualStickListener)
        }.onFailure {
            Log.w(TAG, "Não foi possível registrar VirtualStickStateListener", it)
        }
    }

    private fun startKeyListeners() {
        val keyManager = runCatching { KeyManager.getInstance() }.getOrElse {
            Log.w(TAG, "KeyManager indisponível ao registrar listeners", it)
            return
        }
        runCatching { keyManager.cancelListen(this) }

        fun <T> safeListen(label: String, registerBlock: () -> Unit) {
            runCatching(registerBlock).onFailure {
                Log.w(TAG, "Falha ao assinar chave DJI '$label' (ignorado com segurança)", it)
            }
        }

        safeListen<Boolean>("KeyConnection") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyConnection),
                this,
            ) { _, connected ->
                runCatching {
                    val isConnected = connected == true
                    _isDroneConnected.value = isConnected
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Velocity3D>("KeyAircraftVelocity") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyAircraftVelocity),
                this,
            ) { _, velocity: Velocity3D? ->
                if (velocity == null) return@listen
                runCatching {
                    val nowMs = SystemClock.elapsedRealtime()
                    synchronized(stateLock) {
                        val vxNorth = velocity.x ?: 0.0
                        val vyEast = velocity.y ?: 0.0
                        // DJI NED Z positivo para baixo -> protocolo Z positivo para cima
                        val vzUp = -(velocity.z ?: 0.0)

                        if (lastVelocityTimestampMs > 0L) {
                            val dt = ((nowMs - lastVelocityTimestampMs) / 1000.0).coerceIn(0.0, 0.25)
                            localX += vxNorth * dt
                            localY += vyEast * dt
                        }
                        lastVelocityTimestampMs = nowMs
                        velX = vxNorth
                        velY = vyEast
                        velZ = vzUp
                        hasVelocityUpdate = true
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Attitude>("KeyAircraftAttitude") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyAircraftAttitude),
                this,
            ) { _, attitude: Attitude? ->
                if (attitude == null) return@listen
                runCatching {
                    synchronized(stateLock) {
                        rollRad = Math.toRadians(attitude.roll ?: 0.0)
                        pitchRad = Math.toRadians(attitude.pitch ?: 0.0)
                        yawRad = Math.toRadians(attitude.yaw ?: 0.0)
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Double>("KeyAltitude") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyAltitude),
                this,
            ) { _, alt: Double? ->
                if (alt == null) return@listen
                runCatching {
                    synchronized(stateLock) {
                        altitudeZ = alt.coerceAtLeast(0.0)
                        hasAltitudeUpdate = true
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Int>("KeyUltrasonicHeight") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyUltrasonicHeight),
                this,
            ) { _, ultrasonicDecimeters: Int? ->
                if (ultrasonicDecimeters == null || ultrasonicDecimeters < 0) return@listen
                runCatching {
                    synchronized(stateLock) {
                        // Usa altura ultrassônica/visão inferior (decímetros -> metros) como fallback indoor
                        if (!hasAltitudeUpdate) {
                            altitudeZ = (ultrasonicDecimeters * 0.1).coerceAtLeast(0.0)
                            hasAltitudeUpdate = true
                        }
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Boolean>("KeyIsFlying") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyIsFlying),
                this,
            ) { _, flying: Boolean? ->
                runCatching {
                    synchronized(stateLock) {
                        val nowFlying = flying == true
                        if (nowFlying) {
                            lastWasFlying = true
                        }
                        isFlying = nowFlying
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<Boolean>("KeyAreMotorsOn") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyAreMotorsOn),
                this,
            ) { _, motorsOn: Boolean? ->
                runCatching {
                    synchronized(stateLock) {
                        areMotorsOn = motorsOn == true
                    }
                    publishTelemetrySnapshot()
                }
            }
        }

        safeListen<FlightMode>("KeyFlightMode") {
            keyManager.listen(
                KeyTools.createKey(FlightControllerKey.KeyFlightMode),
                this,
            ) { _, mode: FlightMode? ->
                runCatching {
                    val newMode = mode ?: FlightMode.UNKNOWN
                    var overrideDetail: String? = null
                    synchronized(stateLock) {
                        val prevMode = flightMode
                        flightMode = newMode
                        val leftVirtualStick = (prevMode == FlightMode.VIRTUAL_STICK || _virtualStickActive.value) &&
                            newMode != FlightMode.VIRTUAL_STICK &&
                            newMode != FlightMode.AUTO_TAKE_OFF &&
                            newMode != FlightMode.AUTO_LANDING &&
                            newMode != FlightMode.FORCE_LANDING &&
                            newMode != FlightMode.ATTI_LANDING &&
                            newMode != FlightMode.UNKNOWN &&
                            !virtualStickDisableRequestedByApp
                        if (leftVirtualStick) {
                            overrideDetail = "flight_mode_${prevMode.name}_to_${newMode.name}"
                        }
                    }
                    if (overrideDetail != null) {
                        triggerManualOverride(
                            reasonTag = "rc_pause_pressed",
                            detail = overrideDetail!!,
                        )
                    } else {
                        publishTelemetrySnapshot()
                    }
                }
            }
        }

        safeListen<Int>("KeyChargeRemainingInPercent") {
            keyManager.listen(
                KeyTools.createKey(BatteryKey.KeyChargeRemainingInPercent),
                this,
            ) { _, pct: Int? ->
                if (pct == null) return@listen
                runCatching {
                    synchronized(stateLock) {
                        batteryPct = pct.toDouble().coerceIn(0.0, 100.0)
                    }
                    publishTelemetrySnapshot()
                }
            }
        }
    }

    private fun startCameraDiscovery() {
        runCatching {
            val streamManager = MediaDataCenter.getInstance().cameraStreamManager
            streamManager.setKeepAliveDecoding(true)
            streamManager.removeAvailableCameraUpdatedListener(availableCameraListener)
            streamManager.addAvailableCameraUpdatedListener(availableCameraListener)
            // Tenta anexar câmera principal imediatamente caso já esteja disponível
            attachCameraFrameListener(ComponentIndexType.LEFT_OR_MAIN)
        }.onFailure {
            Log.w(TAG, "Erro ao inicializar CameraStreamManager", it)
        }
    }

    private fun attachCameraFrameListener(cameraIndex: ComponentIndexType) {
        if (cameraListenerRegistered && activeCameraIndex == cameraIndex) return
        runCatching {
            val streamManager = MediaDataCenter.getInstance().cameraStreamManager
            if (cameraListenerRegistered) {
                streamManager.removeFrameListener(cameraFrameListener)
            }
            streamManager.addFrameListener(
                cameraIndex,
                ICameraStreamManager.FrameFormat.RGBA_8888,
                cameraFrameListener,
            )
            activeCameraIndex = cameraIndex
            cameraListenerRegistered = true
            _cameraActive.value = true
            logEvent("CameraStreamManager ativo ($cameraIndex, RGBA->JPEG ${TARGET_WIDTH}x${TARGET_HEIGHT}).")
        }.onFailure {
            _cameraActive.value = false
            Log.w(TAG, "Falha ao registrar CameraFrameListener para $cameraIndex", it)
        }
    }

    private fun detachCameraFrameListener() {
        if (!cameraListenerRegistered) return
        runCatching {
            MediaDataCenter.getInstance().cameraStreamManager.removeFrameListener(cameraFrameListener)
        }
        cameraListenerRegistered = false
        activeCameraIndex = null
        _cameraActive.value = false
    }

    fun resetLocalOrigin() {
        synchronized(stateLock) {
            localX = 0.0
            localY = 0.0
            lastVelocityTimestampMs = 0L
        }
    }

    fun currentTelemetry(): TelemetrySnapshot {
        val snapshot = synchronized(stateLock) {
            val connected = _isDroneConnected.value
            TelemetrySnapshot(
                x = localX,
                y = localY,
                z = altitudeZ,
                vx = velX,
                vy = velY,
                vz = velZ,
                roll = rollRad,
                pitch = pitchRad,
                yaw = yawRad,
                batteryPct = batteryPct,
                flightState = resolveFlightStateLocked(),
                positionValid = connected && (hasVelocityUpdate || hasAltitudeUpdate),
                manualOverride = manualOverrideLatchedInternal,
                manualOverrideReason = manualOverrideReason,
                virtualStickEnabled = _virtualStickActive.value && !manualOverrideLatchedInternal,
                timestamp = DroneProtocol.nowUnixSeconds(),
            )
        }
        _telemetry.value = snapshot
        return snapshot
    }

    private fun publishTelemetrySnapshot() {
        currentTelemetry()
    }

    private fun resolveFlightStateLocked(): String {
        if (emergencyLatched || manualOverrideLatchedInternal) return "EMERGENCY"
        return when (flightMode) {
            FlightMode.AUTO_TAKE_OFF -> "TAKING_OFF"
            FlightMode.AUTO_LANDING, FlightMode.FORCE_LANDING, FlightMode.ATTI_LANDING -> "LANDING"
            else -> when {
                isFlying -> {
                    val speed = hypot(hypot(velX, velY), velZ)
                    if (speed < 0.05) "HOVERING" else "FLYING"
                }
                lastWasFlying && !areMotorsOn -> "LANDED"
                else -> "IDLE"
            }
        }
    }

    /**
     * Ativa a trava de segurança de override físico / Pause no controle RC-N2.
     * Desabilita imediatamente o Virtual Stick, zera comandos e bloqueia qualquer
     * tentativa do PC de retomar controle (`takeoff`/`velocity`) até rearme explícito na UI.
     */
    fun triggerManualOverride(reasonTag: String = "rc_pause_pressed", detail: String = "") {
        val newlyLatched: Boolean
        synchronized(stateLock) {
            newlyLatched = !manualOverrideLatchedInternal
            manualOverrideLatchedInternal = true
            manualOverrideReason = reasonTag
            emergencyLatched = true
            virtualStickDisableRequestedByApp = true
        }
        _manualOverrideLatched.value = true
        _virtualStickActive.value = false
        isVirtualStickEnabling.set(false)

        // 1) Zera comandos e desabilita imediatamente o VirtualStick no MSDK V5
        sendZeroVirtualStick("manual_override:$reasonTag")
        disableVirtualStickNow()

        // 2) Registra no Log de Eventos e notifica imediatamente a ponte TCP para abortar no PC
        if (newlyLatched) {
            val suffix = if (detail.isNotBlank()) " [$detail]" else ""
            logEvent(
                "[SEGURANÇA] Pausa/override físico no RC-N2 detectado$suffix — VirtualStick bloqueado até rearme"
            )
            publishTelemetrySnapshot()
            runCatching { onManualOverride?.invoke(reasonTag) }
        } else {
            publishTelemetrySnapshot()
        }
    }

    /**
     * Libera explicitamente a trava de override físico após confirmação do operador.
     */
    fun rearmControl(source: String = "ui_button") {
        synchronized(stateLock) {
            manualOverrideLatchedInternal = false
            manualOverrideReason = ""
            emergencyLatched = false
            virtualStickDisableRequestedByApp = false
        }
        _manualOverrideLatched.value = false
        logEvent("[SEGURANÇA] Controle rearmado ($source) — VirtualStick liberado para próxima missão.")
        publishTelemetrySnapshot()
    }

    private fun disableVirtualStickNow() {
        if (!_isSdkRegistered.value) return
        runCatching {
            val vs = VirtualStickManager.getInstance()
            runCatching { vs.setVirtualStickAdvancedModeEnabled(false) }
            vs.disableVirtualStick(null)
        }.onFailure {
            Log.w(TAG, "Erro ao desabilitar VirtualStick (tratado)", it)
        }
    }

    // -------------------------------------------------------------------------
    // Comandos de voo vindos do PC (ou botão local de emergência)
    // -------------------------------------------------------------------------

    fun takeoff(targetAltitudeM: Double, onResult: (Boolean, String) -> Unit) {
        if (!_isDroneConnected.value) {
            runCatching { onResult(false, "Drone não conectado ao MSDK V5.") }
            return
        }
        val isOverridden = synchronized(stateLock) { manualOverrideLatchedInternal }
        if (isOverridden) {
            logEvent("[SEGURANÇA] Takeoff bloqueado: trava manualOverrideLatched ativa — toque em 'Rearmar Controle'.")
            runCatching { onResult(false, "manual_override_latched:rc_pause_pressed") }
            return
        }
        synchronized(stateLock) {
            emergencyLatched = false
            virtualStickDisableRequestedByApp = false
        }
        resetLocalOrigin()
        logEvent("Executando decolagem (alvo %.2f m)...".format(targetAltitudeM))

        runCatching {
            val takeoffKey = KeyTools.createKey(FlightControllerKey.KeyStartTakeoff)
            KeyManager.getInstance().performAction(
                takeoffKey,
                object : CommonCallbacks.CompletionCallbackWithParam<EmptyMsg> {
                    override fun onSuccess(t: EmptyMsg?) {
                        runCatching {
                            logEvent("Takeoff aceito pelo controlador de voo.")
                            if (!_manualOverrideLatched.value) {
                                ensureVirtualStickEnabled()
                            }
                            onResult(true, "")
                        }.onFailure {
                            Log.w(TAG, "Erro no callback onSuccess de takeoff", it)
                        }
                    }

                    override fun onFailure(error: IDJIError) {
                        runCatching {
                            val detail = error.description() ?: error.errorCode()
                            logEvent("Falha no takeoff: $detail")
                            onResult(false, detail)
                        }.onFailure {
                            Log.w(TAG, "Erro no callback onFailure de takeoff", it)
                        }
                    }
                },
            )
        }.onFailure { t ->
            val detail = t.message ?: t.javaClass.simpleName
            logEvent("Exceção controlada no takeoff: $detail")
            runCatching { onResult(false, detail) }
        }
    }

    /**
     * Traduz comando de velocidade do protocolo SI (referencial local `GROUND` com Z para cima,
     * `yaw_rate` em rad/s) para `VirtualStickFlightControlParam` no DJI Mobile SDK V5.
     *
     * Convenção oficial DJI MSDK V5 em `FlightCoordinateSystem.GROUND` + `RollPitchControlMode.VELOCITY`:
     * - `roll`  = velocidade Norte/Sul (+X)
     * - `pitch` = velocidade Leste/Oeste (+Y)
     * - `verticalThrottle` = velocidade vertical (+Z para cima)
     * - `yaw`   = velocidade angular em graus/s
     */
    fun sendVelocity(vx: Double, vy: Double, vz: Double, yawRateRadPerSec: Double) {
        if (!_isDroneConnected.value) return
        synchronized(stateLock) {
            if (emergencyLatched || manualOverrideLatchedInternal) return
        }
        ensureVirtualStickEnabled()
        if (_manualOverrideLatched.value) return

        val param = VirtualStickFlightControlParam().apply {
            rollPitchCoordinateSystem = FlightCoordinateSystem.GROUND
            rollPitchControlMode = RollPitchControlMode.VELOCITY
            verticalControlMode = VerticalControlMode.VELOCITY
            yawControlMode = YawControlMode.ANGULAR_VELOCITY
            roll = vx
            pitch = vy
            verticalThrottle = vz
            yaw = Math.toDegrees(yawRateRadPerSec)
        }
        runCatching {
            VirtualStickManager.getInstance().sendVirtualStickAdvancedParam(param)
        }.onFailure {
            Log.w(TAG, "Erro ao enviar VirtualStickAdvancedParam", it)
        }
    }

    /**
     * Zera imediatamente os comandos do `VirtualStickManager` para o drone frear e pairar seguro.
     * Chamado pelo watchdog local de 500 ms, queda de socket TCP ou parada de emergência.
     */
    fun sendZeroVirtualStick(reason: String) {
        if (!_isSdkRegistered.value || !_isDroneConnected.value) return
        if (_manualOverrideLatched.value && !reason.startsWith("manual_override:")) return
        val zeroParam = VirtualStickFlightControlParam().apply {
            rollPitchCoordinateSystem = FlightCoordinateSystem.GROUND
            rollPitchControlMode = RollPitchControlMode.VELOCITY
            verticalControlMode = VerticalControlMode.VELOCITY
            yawControlMode = YawControlMode.ANGULAR_VELOCITY
            roll = 0.0
            pitch = 0.0
            verticalThrottle = 0.0
            yaw = 0.0
        }
        runCatching {
            val vs = VirtualStickManager.getInstance()
            vs.leftStick?.horizontalPosition = 0
            vs.leftStick?.verticalPosition = 0
            vs.rightStick?.horizontalPosition = 0
            vs.rightStick?.verticalPosition = 0
            vs.sendVirtualStickAdvancedParam(zeroParam)
        }.onFailure {
            Log.w(TAG, "Erro ao zerar VirtualStick ($reason)", it)
        }
    }

    fun emergencyHover(reason: String, onResult: ((Boolean, String) -> Unit)? = null) {
        synchronized(stateLock) {
            emergencyLatched = true
        }
        logEvent("EMERGÊNCIA HOVER acionada ($reason) — zerando VirtualStick.")
        sendZeroVirtualStick(reason)
        if (_isDroneConnected.value) {
            runCatching {
                KeyManager.getInstance().performAction(
                    KeyTools.createKey(FlightControllerKey.KeyStopGoHome),
                    null,
                )
            }.onFailure {
                Log.w(TAG, "Falha controlada em KeyStopGoHome durante emergencyHover", it)
            }
        }
        publishTelemetrySnapshot()
        runCatching { onResult?.invoke(true, reason) }
    }

    fun clearEmergencyLatch() {
        synchronized(stateLock) {
            emergencyLatched = false
        }
        publishTelemetrySnapshot()
    }

    fun land(maxVzMps: Double, onResult: (Boolean, String) -> Unit) {
        if (!_isDroneConnected.value) {
            runCatching { onResult(false, "Drone não conectado ao MSDK V5.") }
            return
        }
        logEvent("Iniciando pouso suave (limite PC %.2f m/s)...".format(maxVzMps))
        synchronized(stateLock) {
            virtualStickDisableRequestedByApp = true
        }
        sendZeroVirtualStick("land")

        disableVirtualStickNow()

        runCatching {
            val landKey = KeyTools.createKey(FlightControllerKey.KeyStartAutoLanding)
            KeyManager.getInstance().performAction(
                landKey,
                object : CommonCallbacks.CompletionCallbackWithParam<EmptyMsg> {
                    override fun onSuccess(t: EmptyMsg?) {
                        runCatching {
                            logEvent("AutoLanding aceito pelo controlador de voo.")
                            onResult(true, "")
                        }.onFailure {
                            Log.w(TAG, "Erro no callback onSuccess de land", it)
                        }
                    }

                    override fun onFailure(error: IDJIError) {
                        runCatching {
                            val detail = error.description() ?: error.errorCode()
                            logEvent("Falha ao iniciar pouso: $detail")
                            onResult(false, detail)
                        }.onFailure {
                            Log.w(TAG, "Erro no callback onFailure de land", it)
                        }
                    }
                },
            )
        }.onFailure { t ->
            val detail = t.message ?: t.javaClass.simpleName
            logEvent("Exceção controlada no pouso: $detail")
            runCatching { onResult(false, detail) }
        }
    }

    /**
     * Retorno controlado local (sem acionar GNSS RTH nativo — ambiente interno, R07).
     * O PC comanda a trajetória de retorno em malha fechada via `velocity`.
     */
    fun returnToHome(onResult: (Boolean, String) -> Unit) {
        if (_manualOverrideLatched.value) {
            logEvent("[SEGURANÇA] return_to_home bloqueado: trava manualOverrideLatched ativa.")
            runCatching { onResult(false, "manual_override_latched:rc_pause_pressed") }
            return
        }
        logEvent("Comando return_to_home recebido (retorno local sem GNSS via PC).")
        sendZeroVirtualStick("return_to_home_init")
        ensureVirtualStickEnabled()
        runCatching { onResult(true, "local_indoor_rth_ready") }
    }

    private fun ensureVirtualStickEnabled() {
        if (_manualOverrideLatched.value) return
        if (_virtualStickActive.value || !_isDroneConnected.value) return
        if (!isVirtualStickEnabling.compareAndSet(false, true)) return

        runCatching {
            val vs = VirtualStickManager.getInstance()
            vs.enableVirtualStick(object : CommonCallbacks.CompletionCallback {
                override fun onSuccess() {
                    isVirtualStickEnabling.set(false)
                    if (_manualOverrideLatched.value) {
                        // Override físico ocorreu durante o pedido assíncrono — desabilita imediatamente
                        disableVirtualStickNow()
                        _virtualStickActive.value = false
                        return
                    }
                    vs.setVirtualStickAdvancedModeEnabled(true)
                    _virtualStickActive.value = true
                    logEvent("VirtualStick Advanced Mode habilitado.")
                }

                override fun onFailure(error: IDJIError) {
                    isVirtualStickEnabling.set(false)
                    Log.w(TAG, "Falha ao habilitar VirtualStick: ${error.description()}")
                }
            })
        }.onFailure {
            isVirtualStickEnabling.set(false)
            Log.w(TAG, "Exceção ao habilitar VirtualStick", it)
        }
    }

    fun cleanup() {
        sendZeroVirtualStick("cleanup")
        runCatching { KeyManager.getInstance().cancelListen(this) }
        runCatching {
            val streamManager = MediaDataCenter.getInstance().cameraStreamManager
            streamManager.removeAvailableCameraUpdatedListener(availableCameraListener)
            detachCameraFrameListener()
        }
        runCatching {
            VirtualStickManager.getInstance().removeVirtualStickStateListener(virtualStickListener)
        }
    }

    private fun logEvent(message: String) {
        Log.i(TAG, message)
        runCatching { onEvent(message) }
    }

    companion object {
        private const val TAG = "DjiDroneController"
        const val TARGET_WIDTH = 640
        const val TARGET_HEIGHT = 360
        private const val JPEG_QUALITY = 75
        private const val MIN_FRAME_INTERVAL_MS = 100L // ~10 FPS
    }
}
