package com.example.rlhexapod.servo

import java.io.IOException

/** The way to the servos. Everything but [connected] and [status] is called from the control thread only. */
interface ServoLink {
    val connected: Boolean
    val channelCount: Int
    val status: String

    /** One target per channel, in channel order. A failed or timed-out write is a USB error. */
    @Throws(IOException::class)
    fun write(targetsByChannel: IntArray)

    /**
     * Cap how fast every channel may move, in the Maestro's own units; 0 and 0 mean no limit.
     *
     * A servo that has just been given pulses jumps to its first target as fast as it can, from wherever
     * the leg was left. A cap turns that jump into a slow slew, so the robot doesn't knock itself over.
     * It has to go back to 0 before walking: the policy was trained with no limit.
     */
    @Throws(IOException::class)
    fun writeLimits(speed: Int, acceleration: Int) = Unit

    /** The channel's last target in quarter-µs, as the board reports it. 0 means it has no pulses. */
    @Throws(IOException::class)
    fun readTarget(channel: Int): Int

    /** The board's error flags. Reading them clears them. */
    @Throws(IOException::class)
    fun readErrors(): Int

    /** Drop the connection after an error. */
    fun fail(why: String)
}
