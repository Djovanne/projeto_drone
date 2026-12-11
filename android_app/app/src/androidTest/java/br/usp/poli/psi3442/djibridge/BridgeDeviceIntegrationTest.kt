package br.usp.poli.psi3442.djibridge

import android.Manifest
import androidx.test.core.app.ActivityScenario
import androidx.test.espresso.Espresso.onView
import androidx.test.espresso.action.ViewActions.click
import androidx.test.espresso.assertion.ViewAssertions.matches
import androidx.test.espresso.matcher.ViewMatchers.isDisplayed
import androidx.test.espresso.matcher.ViewMatchers.withId
import androidx.test.espresso.matcher.ViewMatchers.withText
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import androidx.test.rule.GrantPermissionRule
import br.usp.poli.psi3442.djibridge.dji.DjiDroneController
import br.usp.poli.psi3442.djibridge.network.BridgeTcpClient
import br.usp.poli.psi3442.djibridge.network.TcpConnectionState
import br.usp.poli.psi3442.djibridge.protocol.DroneProtocol
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.net.InetAddress
import java.net.ServerSocket
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference

@RunWith(AndroidJUnit4::class)
class BridgeDeviceIntegrationTest {

    @get:Rule
    val permissionRule: GrantPermissionRule = GrantPermissionRule.grant(
        Manifest.permission.ACCESS_FINE_LOCATION,
        Manifest.permission.ACCESS_COARSE_LOCATION,
    )

    @Test
    fun mainActivityLaunchesAndDisplaysBridgeControls() {
        ActivityScenario.launch(MainActivity::class.java).use {
            onView(withId(R.id.tvTitle)).check(matches(isDisplayed()))
            onView(withId(R.id.tvSdkStatus)).check(matches(isDisplayed()))
            onView(withId(R.id.tvDroneStatus)).check(matches(isDisplayed()))
            onView(withId(R.id.tvTcpStatus)).check(matches(isDisplayed()))
            onView(withId(R.id.etPcIp)).check(matches(isDisplayed()))
            onView(withId(R.id.etPcPort)).check(matches(isDisplayed()))
            onView(withId(R.id.etPcPort)).check(matches(withText("5000")))
            onView(withId(R.id.etWatchdogMs)).check(matches(isDisplayed()))
            onView(withId(R.id.etWatchdogMs)).check(matches(withText("1000")))
            onView(withId(R.id.btnConnectToggle)).check(matches(isDisplayed()))
            onView(withId(R.id.btnEmergency)).check(matches(isDisplayed()))

            // Aciona o botão vermelho de emergência local (1 toque, sem diálogo bloqueante)
            onView(withId(R.id.btnEmergency)).perform(click())
        }
    }

    @Test
    fun bridgeTcpClient_exchangesTelemetryAckAndTriggers500msWatchdog() {
        val serverSocket = ServerSocket(0, 1, InetAddress.getByName("127.0.0.1"))
        val port = serverSocket.localPort

        val receivedTelemetry = AtomicReference<JSONObject?>()
        val receivedAck = AtomicReference<JSONObject?>()
        val telemetryLatch = CountDownLatch(1)
        val ackLatch = CountDownLatch(1)
        val allowWatchdogTimeout = CountDownLatch(1)
        val sendRecoveryHeartbeat = CountDownLatch(1)
        val serverError = AtomicReference<Throwable?>()

        val serverThread = Thread {
            try {
                serverSocket.soTimeout = 5_000
                serverSocket.accept().use { client ->
                    client.tcpNoDelay = true
                    client.soTimeout = 3_000
                    val input = DataInputStream(BufferedInputStream(client.getInputStream()))
                    val output = DataOutputStream(BufferedOutputStream(client.getOutputStream()))

                    // 1) Aguarda primeiro pacote de telemetria (0x02 TEL) do BridgeTcpClient
                    val telPacket = DroneProtocol.readPacket(input)
                    assertEquals(DroneProtocol.MSG_TEL, telPacket.msgType)
                    receivedTelemetry.set(DroneProtocol.decodeJsonPayload(telPacket.payload))
                    telemetryLatch.countDown()

                    // 2) Envia heartbeat + comando crítico emergency_hover (seq = 77)
                    DroneProtocol.writeJsonPacket(
                        out = output,
                        msgType = DroneProtocol.MSG_ACK_HB,
                        seq = 1,
                        json = DroneProtocol.buildHeartbeatJson(sender = "pc"),
                    )
                    val emergencyCmd = JSONObject().apply {
                        put("type", "emergency_hover")
                        put("reason", "instrumented_test")
                        put("timestamp", DroneProtocol.nowUnixSeconds())
                    }
                    DroneProtocol.writeJsonPacket(
                        out = output,
                        msgType = DroneProtocol.MSG_CMD,
                        seq = 77,
                        json = emergencyCmd,
                    )

                    // 3) Lê pacotes até receber o ACK referente ao seq 77
                    val deadline = System.currentTimeMillis() + 3_000L
                    while (System.currentTimeMillis() < deadline && receivedAck.get() == null) {
                        val pkt = DroneProtocol.readPacket(input)
                        if (pkt.msgType == DroneProtocol.MSG_ACK_HB) {
                            val json = DroneProtocol.decodeJsonPayload(pkt.payload)
                            if (json.optString("type") == "ack") {
                                receivedAck.set(json)
                                ackLatch.countDown()
                            }
                        }
                    }

                    // 4) Fica em silêncio para disparar o watchdog local de 500 ms no Android
                    allowWatchdogTimeout.await(3, TimeUnit.SECONDS)

                    // 5) Após o teste confirmar o watchdog, envia heartbeat de recuperação
                    if (sendRecoveryHeartbeat.await(3, TimeUnit.SECONDS)) {
                        DroneProtocol.writeJsonPacket(
                            out = output,
                            msgType = DroneProtocol.MSG_ACK_HB,
                            seq = 2,
                            json = DroneProtocol.buildHeartbeatJson(sender = "pc"),
                        )
                        Thread.sleep(300)
                    }
                }
            } catch (t: Throwable) {
                serverError.set(t)
            } finally {
                runCatching { serverSocket.close() }
            }
        }
        serverThread.start()

        val droneController = DjiDroneController()
        val appContext = InstrumentationRegistry.getInstrumentation().targetContext
        val tcpClient = BridgeTcpClient(appContext, droneController)

        try {
            tcpClient.connect("127.0.0.1", port, watchdogTimeoutMs = 500L)

            assertTrue(
                "Servidor local não recebeu pacote TEL em 5 s",
                telemetryLatch.await(5, TimeUnit.SECONDS),
            )
            val tel = receivedTelemetry.get()!!
            assertEquals("telemetry", tel.getString("type"))
            for (field in listOf("x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "battery_pct", "timestamp")) {
                assertTrue("Campo obrigatório '$field' ausente na telemetria", tel.has(field))
            }
            assertTrue("Campo 'flight_state' ausente", tel.has("flight_state"))
            assertTrue("Campo 'position_valid' ausente", tel.has("position_valid"))

            assertTrue(
                "Servidor local não recebeu ACK para emergency_hover em 5 s",
                ackLatch.await(5, TimeUnit.SECONDS),
            )
            val ack = receivedAck.get()!!
            assertEquals("ack", ack.getString("type"))
            assertEquals("emergency_hover", ack.getString("command_type"))
            assertTrue(ack.getBoolean("ok"))
            assertEquals(77, ack.getInt("ref_seq"))

            // Aguarda o watchdog local de 500 ms disparar (silêncio do servidor)
            allowWatchdogTimeout.countDown()
            val watchdogDeadline = System.currentTimeMillis() + 2_000L
            while (System.currentTimeMillis() < watchdogDeadline &&
                tcpClient.uiState.value.state != TcpConnectionState.WATCHDOG_TIMEOUT
            ) {
                Thread.sleep(50)
            }
            assertEquals(TcpConnectionState.WATCHDOG_TIMEOUT, tcpClient.uiState.value.state)
            assertTrue(tcpClient.uiState.value.watchdogTripped)

            // Recupera com novo heartbeat do servidor
            sendRecoveryHeartbeat.countDown()
            val recoveryDeadline = System.currentTimeMillis() + 2_000L
            while (System.currentTimeMillis() < recoveryDeadline &&
                tcpClient.uiState.value.state != TcpConnectionState.CONNECTED
            ) {
                Thread.sleep(50)
            }
            assertEquals(TcpConnectionState.CONNECTED, tcpClient.uiState.value.state)
            assertTrue(tcpClient.uiState.value.txTelemetryCount >= 1L)
            assertTrue(tcpClient.uiState.value.rxCommandCount >= 1L)
        } finally {
            tcpClient.shutdown()
            droneController.cleanup()
            allowWatchdogTimeout.countDown()
            sendRecoveryHeartbeat.countDown()
            serverThread.join(3_000)
            runCatching { serverSocket.close() }
        }

        serverError.get()?.let { throw AssertionError("Erro na thread do servidor TCP de teste", it) }
    }
}
