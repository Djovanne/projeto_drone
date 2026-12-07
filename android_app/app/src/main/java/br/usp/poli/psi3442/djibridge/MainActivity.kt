package br.usp.poli.psi3442.djibridge

import android.Manifest
import android.content.Intent
import android.content.pm.PackageManager
import android.os.Bundle
import android.view.WindowManager
import android.widget.Toast
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.content.edit
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.lifecycleScope
import androidx.lifecycle.repeatOnLifecycle
import br.usp.poli.psi3442.djibridge.databinding.ActivityMainBinding
import br.usp.poli.psi3442.djibridge.dji.DjiDroneController
import br.usp.poli.psi3442.djibridge.dji.TelemetrySnapshot
import br.usp.poli.psi3442.djibridge.network.BridgeTcpClient
import br.usp.poli.psi3442.djibridge.network.TcpConnectionState
import br.usp.poli.psi3442.djibridge.network.TcpUiState
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.launch
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

class MainActivity : AppCompatActivity() {

    private lateinit var binding: ActivityMainBinding
    private lateinit var droneController: DjiDroneController
    private lateinit var tcpClient: BridgeTcpClient

    private val eventLogLines = ArrayDeque<String>()
    private val timeFormat = SimpleDateFormat("HH:mm:ss", Locale.US)

    private val permissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions(),
    ) { results ->
        val denied = results.filterValues { !it }.keys
        if (denied.isNotEmpty()) {
            appendLog("Permissões pendentes: ${denied.joinToString()}")
        }
        droneController.initSdk(this)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)

        ViewCompat.setOnApplyWindowInsetsListener(binding.main) { v, insets ->
            val systemBars = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            v.setPadding(systemBars.left, systemBars.top, systemBars.right, systemBars.bottom)
            insets
        }

        droneController = DjiDroneController(onEvent = ::appendLog)
        tcpClient = BridgeTcpClient(
            context = applicationContext,
            droneController = droneController,
            onEvent = ::appendLog,
        )

        restoreConnectionPreferences()
        setupListeners()
        observeUiState()

        appendLog("Aplicativo ponte PSI3442 iniciado.")
        requestRuntimePermissionsAndInitSdk()
        handleAutomationIntent(intent)
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        handleAutomationIntent(intent)
    }

    private fun handleAutomationIntent(intent: Intent?) {
        if (intent == null) return
        val extraIp = intent.getStringExtra(EXTRA_PC_IP)?.trim()
        val extraPort = intent.getIntExtra(EXTRA_PC_PORT, -1)
        val autoConnect = intent.getBooleanExtra(EXTRA_AUTO_CONNECT, false)
        if (!extraIp.isNullOrEmpty()) {
            binding.etPcIp.setText(extraIp)
        }
        if (extraPort in 1..65535) {
            binding.etPcPort.setText(extraPort.toString())
        }
        if (autoConnect) {
            val ip = binding.etPcIp.text?.toString()?.trim().orEmpty()
            val port = binding.etPcPort.text?.toString()?.trim()?.toIntOrNull() ?: DEFAULT_PORT
            if (ip.isNotEmpty() && port in 1..65535) {
                saveConnectionPreferences(ip, port)
                tcpClient.connect(ip, port)
            }
        }
    }

    private fun restoreConnectionPreferences() {
        val prefs = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
        val savedIp = prefs.getString(KEY_PC_IP, getString(R.string.default_pc_ip))
        val savedPort = prefs.getInt(KEY_PC_PORT, DEFAULT_PORT)
        binding.etPcIp.setText(savedIp)
        binding.etPcPort.setText(savedPort.toString())
    }

    private fun saveConnectionPreferences(ip: String, port: Int) {
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit {
            putString(KEY_PC_IP, ip)
            putInt(KEY_PC_PORT, port)
        }
    }

    private fun setupListeners() {
        binding.btnConnectToggle.setOnClickListener {
            if (tcpClient.isConnectedOrConnecting) {
                tcpClient.disconnect()
            } else {
                val ip = binding.etPcIp.text?.toString()?.trim().orEmpty()
                val portText = binding.etPcPort.text?.toString()?.trim().orEmpty()
                val port = portText.toIntOrNull()

                if (ip.isEmpty()) {
                    binding.tilPcIp.error = "Informe o IP do PC"
                    return@setOnClickListener
                }
                binding.tilPcIp.error = null

                if (port == null || (port !in 1..65535)) {
                    binding.tilPcPort.error = "Porta inválida (1..65535)"
                    return@setOnClickListener
                }
                binding.tilPcPort.error = null

                saveConnectionPreferences(ip, port)
                tcpClient.connect(ip, port)
            }
        }

        // Botão vermelho de Emergência local — ação imediata em 1 toque sem diálogo de confirmação
        binding.btnEmergency.setOnClickListener {
            tcpClient.triggerLocalEmergency()
            Toast.makeText(this, "EMERGÊNCIA LOCAL: VirtualStick zerado!", Toast.LENGTH_SHORT).show()
        }
    }

    private fun observeUiState() {
        lifecycleScope.launch {
            repeatOnLifecycle(Lifecycle.State.STARTED) {
                launch {
                    combine(
                        droneController.sdkStatus,
                        droneController.isSdkRegistered,
                    ) { status, registered -> status to registered }.collect { (status, registered) ->
                        binding.tvSdkStatus.text = status
                        val colorRes = when {
                            registered -> R.color.status_ok
                            status.contains("Falha", ignoreCase = true) ||
                                status.contains("Erro", ignoreCase = true) -> R.color.status_error
                            else -> R.color.status_warn
                        }
                        binding.tvSdkStatus.setTextColor(ContextCompat.getColor(this@MainActivity, colorRes))
                    }
                }

                launch {
                    combine(
                        droneController.isDroneConnected,
                        droneController.telemetry,
                        droneController.cameraActive,
                        tcpClient.uiState,
                    ) { droneConnected, tel, camActive, tcp ->
                        QuadState(droneConnected, tel, camActive, tcp)
                    }.collect { (droneConnected, tel, camActive, tcp) ->
                        binding.tvDroneStatus.text = if (droneConnected) {
                            String.format(
                                Locale.US,
                                "Conectado (Bat %.0f%% | Alt %.2f m | %s)",
                                tel.batteryPct,
                                tel.z,
                                tel.flightState,
                            )
                        } else {
                            getString(R.string.status_disconnected)
                        }
                        binding.tvDroneStatus.setTextColor(
                            ContextCompat.getColor(
                                this@MainActivity,
                                if (droneConnected) R.color.status_ok else R.color.status_neutral,
                            ),
                        )

                        binding.tvTcpStatus.text = tcp.statusText
                        val tcpColor = when (tcp.state) {
                            TcpConnectionState.CONNECTED -> R.color.status_ok
                            TcpConnectionState.CONNECTING -> R.color.status_warn
                            TcpConnectionState.WATCHDOG_TIMEOUT,
                            TcpConnectionState.ERROR,
                            -> R.color.status_error
                            TcpConnectionState.DISCONNECTED -> R.color.status_neutral
                        }
                        binding.tvTcpStatus.setTextColor(ContextCompat.getColor(this@MainActivity, tcpColor))

                        val active = tcpClient.isConnectedOrConnecting
                        binding.btnConnectToggle.text = getString(
                            if (active) R.string.btn_disconnect else R.string.btn_connect,
                        )
                        binding.etPcIp.isEnabled = !active
                        binding.etPcPort.isEnabled = !active

                        binding.tvTelemetrySummary.text = String.format(
                            Locale.US,
                            "Pos: (%.2f, %.2f, %.2f) m | Vel: (%.2f, %.2f, %.2f) m/s\n" +
                                "TX TEL: %d | TX IMG: %d | RX CMD: %d | Cam 640x360: %s",
                            tel.x,
                            tel.y,
                            tel.z,
                            tel.vx,
                            tel.vy,
                            tel.vz,
                            tcp.txTelemetryCount,
                            tcp.txFrameCount,
                            tcp.rxCommandCount,
                            if (camActive) "ON" else "OFF",
                        )
                    }
                }
            }
        }
    }

    private fun requestRuntimePermissionsAndInitSdk() {
        val requiredPermissions = arrayOf(
            Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.ACCESS_COARSE_LOCATION,
        )
        val missing = requiredPermissions.filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isNotEmpty()) {
            permissionLauncher.launch(missing.toTypedArray())
        } else {
            droneController.initSdk(this)
        }
    }

    private fun appendLog(message: String) {
        val now = Date()
        runOnUiThread {
            if (isDestroyed || isFinishing) return@runOnUiThread
            val line = "[${timeFormat.format(now)}] $message"
            if (eventLogLines.size >= MAX_LOG_LINES) {
                eventLogLines.removeFirst()
            }
            eventLogLines.addLast(line)
            if (::binding.isInitialized) {
                binding.tvEventLog.text = eventLogLines.joinToString("\n")
            }
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        tcpClient.shutdown()
        droneController.cleanup()
    }

    private data class QuadState(
        val droneConnected: Boolean,
        val telemetry: TelemetrySnapshot,
        val cameraActive: Boolean,
        val tcp: TcpUiState,
    )

    companion object {
        private const val PREFS_NAME = "psi3442_bridge_prefs"
        private const val KEY_PC_IP = "pc_ip"
        private const val KEY_PC_PORT = "pc_port"
        private const val DEFAULT_PORT = 5000
        private const val MAX_LOG_LINES = 12
        const val EXTRA_PC_IP = "extra_pc_ip"
        const val EXTRA_PC_PORT = "extra_pc_port"
        const val EXTRA_AUTO_CONNECT = "extra_auto_connect"
    }
}
