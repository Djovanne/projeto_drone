package br.usp.poli.psi3442.djibridge.protocol

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.FilterInputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder

class DroneProtocolTest {

    @Test
    fun encodeAndReadPacket_matchesBigEndian2sBIHHeader() {
        val baos = ByteArrayOutputStream()
        val out = DataOutputStream(baos)
        val payload = "{\"type\":\"telemetry\",\"timestamp\":1733500002.15}".toByteArray(Charsets.UTF_8)

        DroneProtocol.writePacket(out, DroneProtocol.MSG_TEL, 0x1234, payload)

        val wire = baos.toByteArray()
        assertEquals(9 + payload.size, wire.size)
        // Magic "DR" (0x44, 0x52)
        assertEquals(0x44.toByte(), wire[0])
        assertEquals(0x52.toByte(), wire[1])
        // MsgType = 0x02 (TEL)
        assertEquals(0x02.toByte(), wire[2])
        // PayloadLen big-endian uint32
        val headerBuf = ByteBuffer.wrap(wire, 3, 6).order(ByteOrder.BIG_ENDIAN)
        assertEquals(payload.size, headerBuf.int)
        // Seq big-endian uint16
        assertEquals(0x1234, headerBuf.short.toInt() and 0xFFFF)

        val packet = DroneProtocol.readPacket(DataInputStream(ByteArrayInputStream(wire)))
        assertEquals(DroneProtocol.MSG_TEL, packet.msgType)
        assertEquals(0x1234, packet.seq)
        assertArrayEquals(payload, packet.payload)
    }

    @Test
    fun readPacket_handlesExtremeTcpFragmentationOneByteAtATime() {
        val baos = ByteArrayOutputStream()
        val out = DataOutputStream(baos)
        val payload = "{\"type\":\"velocity\",\"vx\":0.25,\"vy\":0.0,\"vz\":0.0,\"yaw_rate\":-0.15,\"timestamp\":1.5}"
            .toByteArray(Charsets.UTF_8)
        DroneProtocol.writePacket(out, DroneProtocol.MSG_CMD, 42, payload)

        val oneByteChunkStream = object : FilterInputStream(ByteArrayInputStream(baos.toByteArray())) {
            override fun read(b: ByteArray, off: Int, len: Int): Int {
                return super.read(b, off, minOf(len, 1))
            }
        }

        val packet = DroneProtocol.readPacket(DataInputStream(oneByteChunkStream))
        assertEquals(DroneProtocol.MSG_CMD, packet.msgType)
        assertEquals(42, packet.seq)
        assertArrayEquals(payload, packet.payload)
    }

    @Test
    fun writeImagePacket_prependsBigEndianFloat64TimestampAndRawJpeg() {
        val baos = ByteArrayOutputStream()
        val out = DataOutputStream(baos)
        val fakeJpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 0x01, 0x02, 0xFF.toByte(), 0xD9.toByte())
        val ts = 1733500002.75

        DroneProtocol.writeImagePacket(out, seq = 7, timestampSec = ts, jpegBytes = fakeJpeg)

        val packet = DroneProtocol.readPacket(DataInputStream(ByteArrayInputStream(baos.toByteArray())))
        assertEquals(DroneProtocol.MSG_IMG, packet.msgType)
        assertEquals(7, packet.seq)
        assertEquals(8 + fakeJpeg.size, packet.payload.size)

        val buf = ByteBuffer.wrap(packet.payload).order(ByteOrder.BIG_ENDIAN)
        assertEquals(ts, buf.double, 1e-9)
        val extractedJpeg = ByteArray(fakeJpeg.size)
        buf.get(extractedJpeg)
        assertArrayEquals(fakeJpeg, extractedJpeg)
    }

    @Test(expected = IllegalArgumentException::class)
    fun readPacket_rejectsInvalidMagic() {
        val invalidHeader = ByteBuffer.allocate(9).order(ByteOrder.BIG_ENDIAN).apply {
            put('X'.code.toByte())
            put('Y'.code.toByte())
            put(DroneProtocol.MSG_CMD.toByte())
            putInt(0)
            putShort(0)
        }.array()

        DroneProtocol.readPacket(DataInputStream(ByteArrayInputStream(invalidHeader)))
    }

    @Test
    fun encodeHeader_masksSequenceWrapAround() {
        val header = DroneProtocol.encodeHeader(DroneProtocol.MSG_ACK_HB, 0x1_0005, 10)
        val seq = ByteBuffer.wrap(header, 7, 2).order(ByteOrder.BIG_ENDIAN).short.toInt() and 0xFFFF
        assertEquals(5, seq)
        assertTrue(header[0] == DroneProtocol.MAGIC_0 && header[1] == DroneProtocol.MAGIC_1)
    }
}
