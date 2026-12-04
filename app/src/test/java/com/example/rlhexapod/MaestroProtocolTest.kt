package com.example.rlhexapod

import com.example.rlhexapod.servo.MaestroProtocol
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class MaestroProtocolTest {
    private fun bytes(vararg v: Int) = ByteArray(v.size) { v[it].toByte() }

    @Test
    fun theBriefsExample1500UsOnChannel3() {
        assertArrayEquals(bytes(0x84, 0x03, 0x70, 0x2E), MaestroProtocol.setTarget(3, 6000))
    }

    @Test
    fun targetZeroMeansNoPulses() {
        assertArrayEquals(bytes(0x84, 0x05, 0x00, 0x00), MaestroProtocol.setTarget(5, 0))
    }

    @Test
    fun setMultipleTargetsIsInChannelOrder() {
        assertArrayEquals(
            bytes(0x9F, 3, 0, 0x70, 0x2E, 0x00, 0x00, 0x10, 0x3E),
            MaestroProtocol.setMultipleTargets(intArrayOf(6000, 0, 7952)),
        )
    }

    @Test
    fun oneByOneMatchesSetTarget() {
        assertArrayEquals(
            bytes(0x84, 0, 0x70, 0x2E, 0x84, 1, 0x00, 0x00),
            MaestroProtocol.setTargetsOneByOne(intArrayOf(6000, 0)),
        )
    }

    @Test
    fun setLimitsIsSpeedThenAccelerationOnEveryChannel() {
        assertArrayEquals(
            bytes(
                0x87, 0, 27, 0, 0x89, 0, 9, 0,
                0x87, 1, 27, 0, 0x89, 1, 9, 0,
            ),
            MaestroProtocol.setLimits(2, 27, 9),
        )
    }

    @Test
    fun zeroLimitsMeanNoLimit() {
        assertArrayEquals(bytes(0x87, 0, 0, 0, 0x89, 0, 0, 0), MaestroProtocol.setLimits(1, 0, 0))
    }

    @Test
    fun aLimitOverSevenBitsSplitsLikeATarget() {
        // 200 = 0b1100_1000: 0x48 in the low seven bits, 1 in the high.
        assertArrayEquals(bytes(0x87, 0, 0x48, 0x01, 0x89, 0, 0x00, 0x00), MaestroProtocol.setLimits(1, 200, 0))
    }

    @Test
    fun getPositionAndItsReply() {
        assertArrayEquals(bytes(0x90, 7), MaestroProtocol.getPosition(7))
        // Whole bytes this time, not 7-bit pieces: 6000 = 0x1770.
        assertEquals(6000, MaestroProtocol.word(0x70.toByte(), 0x17.toByte()))
        assertEquals(10000, MaestroProtocol.word(0x10.toByte(), 0x27.toByte()))
        assertEquals(0xFFFF, MaestroProtocol.word(0xFF.toByte(), 0xFF.toByte()))
    }

    @Test
    fun boards() {
        assertTrue(MaestroProtocol.isMini(0x008B))
        assertEquals(18, MaestroProtocol.channelCount(0x008B))
        assertFalse("Micro 6 has no Set Multiple Targets", MaestroProtocol.isMini(0x0089))
        assertEquals(6, MaestroProtocol.channelCount(0x0089))
    }
}
