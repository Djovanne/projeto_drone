package br.usp.poli.psi3442.djibridge.protocol

import org.json.JSONObject
import java.io.DataInputStream
import java.io.DataOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.charset.StandardCharsets

/**
 * Implementação exata do protocolo binário multiplexado PC <-> Android (TCP / JSON / JPEG)
 * especificado em `drone_system/docs/ANDROID_BRIDGE_PROTOCOL.md` (`struct "!2sBIH"`).
 *
 * Cabeçalho fixo de 9 bytes em Big-Endian:
 * - Bytes 0..1 : Magic ASCII `"DR"` (`0x44, 0x52`)
 * - Byte  2    : `MsgType` (`uint8`: 0x01=CMD, 0x02=TEL, 0x03=IMG, 0x04=ACK_HB)
 * - Bytes 3..6 : `PayloadLen` (`uint32`, máx. 10 MiB)
 * - Bytes 7..8 : `Seq` (`uint16`, 0..65535)
 */
object DroneProtocol {
    const val MAGIC_0: Byte = 0x44 // 'D'
    const val MAGIC_1: Byte = 0x52 // 'R'
    const val HEADER_SIZE: Int = 9
    const val IMAGE_TS_SIZE: Int = 8

    const val MSG_CMD: Int = 0x01
    const val MSG_TEL: Int = 0x02
    const val MSG_IMG: Int = 0x03
    const val MSG_ACK_HB: Int = 0x04

    const val MAX_PAYLOAD_SIZE: Int = 10 * 1024 * 1024 // 10 MiB

    data class Packet(
        val msgType: Int,
        val seq: Int,
        val payload: ByteArray,
    ) {
        override fun equals(other: Any?): Boolean {
            if (this === other) return true
            if (other !is Packet) return false
            return msgType == other.msgType && seq == other.seq && payload.contentEquals(other.payload)
        }

        override fun hashCode(): Int {
            var result = msgType
            result = 31 * result + seq
            result = 31 * result + payload.contentHashCode()
            return result
        }
    }

    fun nowUnixSeconds(): Double = System.currentTimeMillis() / 1000.0

    fun encodeHeader(msgType: Int, seq: Int, payloadLen: Int): ByteArray {
        require(payloadLen in 0..MAX_PAYLOAD_SIZE) {
            "PayloadLen fora do limite permitido: $payloadLen"
        }
        return ByteBuffer.allocate(HEADER_SIZE)
            .order(ByteOrder.BIG_ENDIAN)
            .apply {
                put(MAGIC_0)
                put(MAGIC_1)
                put(msgType.toByte())
                putInt(payloadLen)
                putShort((seq and 0xFFFF).toShort())
            }
            .array()
    }

    fun writePacket(out: DataOutputStream, msgType: Int, seq: Int, payload: ByteArray) {
        val header = encodeHeader(msgType, seq, payload.size)
        synchronized(out) {
            out.write(header)
            if (payload.isNotEmpty()) {
                out.write(payload)
            }
            out.flush()
        }
    }

    fun writeJsonPacket(out: DataOutputStream, msgType: Int, seq: Int, json: JSONObject) {
        require(msgType != MSG_IMG) { "Use writeImagePacket para mensagens MSG_IMG." }
        if (!json.has("timestamp")) {
            json.put("timestamp", nowUnixSeconds())
        }
        val bytes = json.toString().toByteArray(StandardCharsets.UTF_8)
        writePacket(out, msgType, seq, bytes)
    }

    fun writeImagePacket(
        out: DataOutputStream,
        seq: Int,
        timestampSec: Double,
        jpegBytes: ByteArray,
    ) {
        require(jpegBytes.isNotEmpty()) { "Frame JPEG vazio não pode ser enviado." }
        val payload = ByteBuffer.allocate(IMAGE_TS_SIZE + jpegBytes.size)
            .order(ByteOrder.BIG_ENDIAN)
            .apply {
                putDouble(timestampSec)
                put(jpegBytes)
            }
            .array()
        writePacket(out, MSG_IMG, seq, payload)
    }

    /**
     * Lê exatamente um pacote completo do stream TCP usando [DataInputStream.readFully]
     * para evitar problemas de fragmentação de pacotes TCP.
     */
    fun readPacket(input: DataInputStream): Packet {
        val header = ByteArray(HEADER_SIZE)
        input.readFully(header)

        val buf = ByteBuffer.wrap(header).order(ByteOrder.BIG_ENDIAN)
        val m0 = buf.get()
        val m1 = buf.get()
        require(m0 == MAGIC_0 && m1 == MAGIC_1) {
            "Magic inválido no cabeçalho TCP: 0x%02X 0x%02X".format(m0, m1)
        }

        val msgType = buf.get().toInt() and 0xFF
        val payloadLen = buf.int
        val seq = buf.short.toInt() and 0xFFFF
        require(payloadLen in 0..MAX_PAYLOAD_SIZE) {
            "PayloadLen inválido: $payloadLen"
        }

        val payload = ByteArray(payloadLen)
        if (payloadLen > 0) {
            input.readFully(payload)
        }
        return Packet(msgType = msgType, seq = seq, payload = payload)
    }

    fun decodeJsonPayload(payload: ByteArray): JSONObject {
        val text = String(payload, StandardCharsets.UTF_8)
        return JSONObject(text)
    }

    fun buildTelemetryJson(
        x: Double,
        y: Double,
        z: Double,
        vx: Double,
        vy: Double,
        vz: Double,
        roll: Double,
        pitch: Double,
        yaw: Double,
        batteryPct: Double,
        flightState: String,
        positionValid: Boolean,
        timestampSec: Double = nowUnixSeconds(),
        manualOverride: Boolean = false,
        manualOverrideReason: String = "",
        virtualStickEnabled: Boolean = false,
    ): JSONObject = JSONObject().apply {
        put("type", "telemetry")
        put("x", x)
        put("y", y)
        put("z", z)
        put("vx", vx)
        put("vy", vy)
        put("vz", vz)
        put("roll", roll)
        put("pitch", pitch)
        put("yaw", yaw)
        put("battery_pct", batteryPct)
        put("flight_state", flightState)
        put("position_valid", positionValid)
        put("manual_override", manualOverride)
        put("manual_override_reason", manualOverrideReason)
        put("virtual_stick_enabled", virtualStickEnabled)
        put("timestamp", timestampSec)
    }

    fun buildAckJson(
        commandType: String,
        ok: Boolean,
        refSeq: Int,
        detail: String = "",
        timestampSec: Double = nowUnixSeconds(),
    ): JSONObject = JSONObject().apply {
        put("type", "ack")
        put("command_type", commandType)
        put("ok", ok)
        put("ref_seq", refSeq)
        put("detail", detail)
        put("timestamp", timestampSec)
    }

    fun buildHeartbeatJson(
        sender: String = "android",
        timestampSec: Double = nowUnixSeconds(),
    ): JSONObject = JSONObject().apply {
        put("type", "heartbeat")
        put("sender", sender)
        put("timestamp", timestampSec)
    }
}
