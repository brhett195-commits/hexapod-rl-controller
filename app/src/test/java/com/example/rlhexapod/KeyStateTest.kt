package com.example.rlhexapod

import com.example.rlhexapod.control.KeyState
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

class KeyStateTest {
    private val tab = Any()
    private val otherTab = Any()
    private val keys = KeyState(Fixtures.config)
    private val ms = 1_000_000L
    private val t0 = 1000 * ms

    private fun command(k: String) = DoubleArray(3).also { keys.command(k, it) }

    @Test
    fun valuesComeFromTheConfig() {
        assertArrayEquals(doubleArrayOf(0.11, 0.0, 0.0), command("W"), 1e-12)
        assertArrayEquals(doubleArrayOf(-0.11, 0.0, 0.0), command("S"), 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.113, 0.0), command("A"), 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, -0.113, 0.0), command("D"), 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.426), command("Q"), 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, -0.426), command("E"), 1e-12)
    }

    @Test
    fun keysAddTogether() {
        assertArrayEquals(doubleArrayOf(0.11, 0.0, 0.426), command("WQ"), 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), command("WS"), 1e-12)
    }

    @Test
    fun deadManClearsAfter300Ms() {
        keys.onKeys(tab, "W", t0)
        assertEquals("W", keys.activeKeys(t0 + 300 * ms))
        assertEquals("", keys.activeKeys(t0 + 301 * ms))
    }

    @Test
    fun aReSendKeepsItAlive() {
        keys.onKeys(tab, "W", t0)
        keys.onKeys(tab, "W", t0 + 250 * ms)
        assertEquals("W", keys.activeKeys(t0 + 500 * ms))
    }

    @Test
    fun aRepeatedKeyInAMessageDoesntCountTwice() {
        keys.onKeys(tab, "ww", t0)
        assertEquals("W", keys.activeKeys(t0))
    }

    @Test
    fun unknownKeysAreDropped() {
        keys.onKeys(tab, "WX!", t0)
        assertEquals("W", keys.activeKeys(t0))
    }

    @Test
    fun anIdleSecondTabDoesntClearTheDrivingTab() {
        keys.onKeys(tab, "W", t0)
        keys.onKeys(otherTab, "", t0 + 50 * ms)
        assertEquals("W", keys.activeKeys(t0 + 60 * ms))
    }

    @Test
    fun anIdleSecondTabDoesntKeepADeadTabsKeyAlive() {
        keys.onKeys(tab, "W", t0)
        for (i in 1..10) keys.onKeys(otherTab, "", t0 + i * 100 * ms)
        assertEquals("", keys.activeKeys(t0 + 1000 * ms))
    }

    @Test
    fun theDrivingTabCanReleaseAndAnotherCanTakeOver() {
        keys.onKeys(tab, "W", t0)
        keys.onKeys(tab, "", t0 + 10 * ms)
        assertEquals("", keys.activeKeys(t0 + 20 * ms))
        keys.onKeys(otherTab, "S", t0 + 30 * ms)
        assertEquals("S", keys.activeKeys(t0 + 40 * ms))
    }
}
