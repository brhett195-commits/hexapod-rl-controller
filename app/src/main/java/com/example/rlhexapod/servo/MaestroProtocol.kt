package com.example.rlhexapod.servo

/** Pololu Maestro Compact protocol bytes. Targets are in quarter-microseconds; target 0 means no pulses. */
object MaestroProtocol {
    const val VENDOR_POLOLU = 0x1FFB

    private const val SET_TARGET = 0x84
    private const val SET_SPEED = 0x87
    private const val SET_ACCELERATION = 0x89
    private const val SET_MULTIPLE_TARGETS = 0x9F
    private const val GET_POSITION = 0x90
    private const val GET_ERRORS = 0xA1

    private val MINI_CHANNELS = mapOf(0x008A to 12, 0x008B to 18, 0x008C to 24)
    private const val MICRO_6 = 0x0089

    /** Only Mini Maestros understand Set Multiple Targets. */
    fun isMini(productId: Int) = productId in MINI_CHANNELS

    fun channelCount(productId: Int) = when (productId) {
        MICRO_6 -> 6
        else -> MINI_CHANNELS[productId] ?: 18 // an unknown board: assume the 18-channel one the robot was built with
    }

    fun setTarget(channel: Int, quarterUs: Int) = byteArrayOf(
        SET_TARGET.toByte(),
        channel.toByte(),
        (quarterUs and 0x7F).toByte(),
        ((quarterUs shr 7) and 0x7F).toByte(),
    )

    /** `targets` is in channel order, starting at channel 0. */
    fun setMultipleTargets(targets: IntArray): ByteArray {
        val bytes = ByteArray(3 + targets.size * 2)
        bytes[0] = SET_MULTIPLE_TARGETS.toByte()
        bytes[1] = targets.size.toByte()
        bytes[2] = 0
        for (i in targets.indices) {
            bytes[3 + i * 2] = (targets[i] and 0x7F).toByte()
            bytes[4 + i * 2] = ((targets[i] shr 7) and 0x7F).toByte()
        }
        return bytes
    }

    /** One Set Target per channel, for boards without Set Multiple Targets. */
    fun setTargetsOneByOne(targets: IntArray): ByteArray {
        val bytes = ByteArray(targets.size * 4)
        for (i in targets.indices) setTarget(i, targets[i]).copyInto(bytes, i * 4)
        return bytes
    }

    /**
     * Set Speed and Set Acceleration on every channel, in one buffer.
     *
     * Speed is in quarter-µs per 10 ms and acceleration in quarter-µs per 10 ms per 80 ms; 0 means no limit.
     * A limit is what stops a servo that has just been given pulses from slamming to its first target from
     * wherever it happens to be, so the robot doesn't throw itself over while it is standing up.
     */
    fun setLimits(channels: Int, speed: Int, acceleration: Int): ByteArray {
        val bytes = ByteArray(channels * 8)
        for (ch in 0 until channels) {
            valueCommand(SET_SPEED, ch, speed).copyInto(bytes, ch * 8)
            valueCommand(SET_ACCELERATION, ch, acceleration).copyInto(bytes, ch * 8 + 4)
        }
        return bytes
    }

    private fun valueCommand(command: Int, channel: Int, value: Int) = byteArrayOf(
        command.toByte(),
        channel.toByte(),
        (value and 0x7F).toByte(),
        ((value shr 7) and 0x7F).toByte(),
    )

    fun getPosition(channel: Int) = byteArrayOf(GET_POSITION.toByte(), channel.toByte())

    fun getErrors() = byteArrayOf(GET_ERRORS.toByte())

    /** A two-byte reply: low byte, then high byte. */
    fun word(low: Byte, high: Byte) = (low.toInt() and 0xFF) or ((high.toInt() and 0xFF) shl 8)
}
